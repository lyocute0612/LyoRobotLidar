"""Translate the on-screen drive buttons to velocity."""

X_SCALE, Y_SCALE, TURN_SCALE = 0.20, 0.16, 0.55


def joy_velocity(axes, speed=None):
    lateral, forward, turn = axes
    if speed is not None:
        # Desktop buttons use half-scale translation and 0.4-scale rotation.
        return forward * 2 * speed, lateral * 2 * min(speed, .12), turn * TURN_SCALE
    return forward * X_SCALE, lateral * Y_SCALE, turn * TURN_SCALE
