"""Measure raw odometry and calculate calibration from independent references."""

import json
import math
import os
from pathlib import Path
from statistics import median


def calibration_path():
    config = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return config / "lyorobotlidar" / "odometry.json"


def load_odometry_scales(path):
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        return None
    if not isinstance(data, dict):
        raise ValueError("Expected an odometry calibration object")
    scales = tuple(data.get(key) for key in ("x", "y", "yaw"))
    if not all(type(value) in (int, float) and .5 <= value <= 2. for value in scales):
        raise ValueError("Odometry scales x, y and yaw must be between 0.5 and 2.0")
    return scales


class CalibratedOdometry:
    """Scale body-frame increments, then integrate them in the corrected odom frame."""

    def __init__(self, scales):
        self.scales = scales
        self.raw = self.corrected = None

    def apply(self, message):
        raw = planar_pose(message)
        sx, sy, sw = self.scales
        if self.raw is None:
            self.corrected = raw
        else:
            x, y, yaw = self.raw
            dx, dy = raw[0] - x, raw[1] - y
            turn = math.remainder(raw[2] - yaw, math.tau)
            mid = yaw + turn / 2
            body_x = sx * (math.cos(mid) * dx + math.sin(mid) * dy)
            body_y = sy * (-math.sin(mid) * dx + math.cos(mid) * dy)
            x, y, yaw = self.corrected
            corrected_turn = sw * turn
            mid = yaw + corrected_turn / 2
            self.corrected = (x + math.cos(mid) * body_x - math.sin(mid) * body_y,
                              y + math.sin(mid) * body_x + math.cos(mid) * body_y,
                              math.remainder(yaw + corrected_turn, math.tau))
        self.raw = raw
        x, y, yaw = self.corrected
        pose, twist = message.pose.pose, message.twist.twist
        pose.position.x, pose.position.y = x, y
        pose.orientation.x = pose.orientation.y = 0.
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        twist.linear.x *= sx
        twist.linear.y *= sy
        twist.angular.z *= sw
        # Twist covariance uses the robot frame and the same per-axis scales.
        factors = (sx, sy, 1., 1., 1., sw)
        for row, row_factor in enumerate(factors):
            for col, col_factor in enumerate(factors):
                message.twist.covariance[row * 6 + col] *= row_factor * col_factor
        # Board pose covariance is an uncertainty estimate, retain it conservatively.
        spatial = max(1., sx, sy)
        factors = (spatial, spatial, 1., 1., 1., max(1., sw))
        for row, row_factor in enumerate(factors):
            for col, col_factor in enumerate(factors):
                message.pose.covariance[row * 6 + col] *= row_factor * col_factor


def planar_pose(message):
    pose = message.pose.pose
    p, q = pose.position, pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w))):
        return None
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not .5 <= norm <= 1.5:
        return None
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm ** 2 - 2 * (q.y ** 2 + q.z ** 2))
    return p.x, p.y, yaw


class PoseMeasurement:
    """Measure translation in the initial chassis frame and unwrap each yaw step."""

    def __init__(self):
        self.start = self.last = None
        self.rotation = 0.

    def add(self, pose):
        if self.start is None:
            self.start = pose
        else:
            self.rotation += math.remainder(pose[2] - self.last[2], math.tau)
        self.last = pose

    def result(self):
        x, y, yaw = self.start
        dx, dy = self.last[0] - x, self.last[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy, math.degrees(self.rotation)


def counts_per_turn(turns, deltas):
    if not math.isfinite(turns) or turns <= 0:
        raise ValueError("Wheel turns must be finite and greater than zero.")
    counts = tuple(abs(delta) / turns for delta in deltas)
    if not all(map(math.isfinite, counts)):
        raise ValueError("The counts per wheel turn exceed the supported range.")
    return counts


def odometry_scale(actual, indicated):
    if not all(map(math.isfinite, (actual, indicated))) or not actual or not indicated:
        raise ValueError("The measured and odometry values must be finite and nonzero.")
    scale = actual / indicated
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("The measured and odometry values must have the same sign and a finite ratio.")
    return scale


def calibration_report(args):
    lines = []
    if args.ticks is not None:
        deltas = tuple(map(int, args.ticks[1:]))
        counts = counts_per_turn(float(args.ticks[0]), deltas)
        lines.append("Counts per wheel revolution (raw sign in parentheses):")
        for port, (count, delta) in enumerate(zip(counts, deltas), 1):
            lines.append(f"  M{port}: {count:.2f} ({delta:+d})" if delta else f"  M{port}: no change measured")
        if all(deltas):
            lines.append(f"  Median of four ports: {median(counts):.2f} counts/rev. Confirm against the motor model.")
    for label, measurements in (("Forward X", args.forward), ("Lateral Y", args.lateral),
                                ("Yaw", args.yaw)):
        if measurements:
            scales = [odometry_scale(actual, indicated) for actual, indicated in measurements]
            runs = ", ".join(f"{value:.5f}" for value in scales)
            lines.append(f"{label}: multiply the reported odometry by {median(scales):.5f} (runs: {runs})")
    lines.append("Reference results only. Use new odometry measurements after changing counts/rev.")
    return "\n".join(lines)
