#include "drive_core.h"

#include <math.h>
#include <stddef.h>

/* Logical order is front-left, rear-left, front-right, rear-right.
 * Port indexes are zero-based. Encoder and PWM share the same mapping. */
static const unsigned int factory_ports[WHEEL_COUNT] = {0, 1, 2, 3};
static const unsigned int original_lyo_ports[WHEEL_COUNT] = {2, 0, 3, 1};
static const int64_t timeout_us = 250000;
static const double stall_seconds = .35;
static const double stall_expected_ticks = 4.;

static const unsigned int *wheel_ports(const DriveConfig *config)
{
    return config->wiring == WIRING_ORIGINAL_LYO ? original_lyo_ports : factory_ports;
}

static double clamp(double value, double low, double high)
{
    return fmax(low, fmin(high, value));
}

static bool is_zero(Twist2D v)
{
    return v.x == 0 && v.y == 0 && v.yaw == 0;
}

static int64_t delta_ticks(int32_t current, int32_t previous)
{
    const uint32_t diff = (uint32_t)current - (uint32_t)previous;
    return diff <= INT32_MAX ? (int64_t)diff : (int64_t)diff - INT64_C(4294967296);
}

void drive_init(DriveCore *drive, DriveConfig config)
{
    *drive = (DriveCore){.config = config};
}

void drive_revoke(DriveCore *drive)
{
    drive->armed = false;
    drive->desired = (Twist2D){0};
}

void drive_command(DriveCore *drive, Twist2D velocity, int64_t now_us)
{
    if (drive->encoder_fault_ports ||
        !isfinite(velocity.x) || !isfinite(velocity.y) || !isfinite(velocity.yaw)) {
        drive_revoke(drive);
        return;
    }
    if (drive->armed && now_us - drive->command_us >= timeout_us) {
        drive_revoke(drive);
    }
    if (!drive->armed && !is_zero(velocity)) {
        return;
    }
    drive->armed = true;
    drive->command_us = now_us;
    const double norm = hypot(velocity.x, velocity.y);
    const double scale = norm > .12 ? .12 / norm : 1.;
    drive->desired = (Twist2D){velocity.x * scale, velocity.y * scale, clamp(velocity.yaw, -.35, .35)};
}

void drive_targets(const DriveConfig *config, Twist2D body, double port[WHEEL_COUNT])
{
    const unsigned int *ports = wheel_ports(config);
    const double side = config->mecanum ? body.y : 0.;
    const double turn = body.yaw * config->turn_radius;
    const double wheel[WHEEL_COUNT] = {
        body.x - side - turn, body.x + side - turn,
        body.x + side + turn, body.x - side + turn,
    };
    double peak = .18;
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        peak = fmax(peak, fabs(wheel[i]));
    }
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        port[ports[i]] = config->direction[i] * wheel[i] * (.18 / peak);
    }
}

Twist2D drive_velocity(const DriveConfig *config, const double port[WHEEL_COUNT])
{
    const unsigned int *ports = wheel_ports(config);
    double w[WHEEL_COUNT];
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        w[i] = config->direction[i] * port[ports[i]];
    }
    return (Twist2D){
        .x = (w[0] + w[1] + w[2] + w[3]) / 4.,
        .y = config->mecanum ? (-w[0] + w[1] + w[2] - w[3]) / 4. : 0.,
        .yaw = (-w[0] - w[1] + w[2] + w[3]) / (4. * config->turn_radius),
    };
}

void drive_encoder_port_counts(const DriveCore *drive, int64_t ports[WHEEL_COUNT])
{
    const unsigned int *mapping = wheel_ports(&drive->config);
    for (size_t wheel = 0; wheel < WHEEL_COUNT; ++wheel) {
        ports[mapping[wheel]] = drive->config.direction[wheel] * drive->wheel_counts[wheel];
    }
}

void drive_step(DriveCore *drive, const int32_t raw[WHEEL_COUNT], double elapsed,
                int64_t now_us, int duty_limit, int port_pwm[WHEEL_COUNT])
{
    int64_t delta[WHEEL_COUNT];
    double velocity[WHEEL_COUNT];
    bool valid = drive->started && elapsed > 0. && elapsed <= .05;
    for (size_t port = 0; port < WHEEL_COUNT; ++port) {
        delta[port] = delta_ticks(raw[port], drive->raw_counts[port]);
        drive->raw_counts[port] = raw[port];
        valid = valid && fabs((double)delta[port]) * drive->config.metres_per_tick <= 2. * elapsed;
    }
    drive->started = true;
    if (valid) {
        const unsigned int *ports = wheel_ports(&drive->config);
        for (size_t wheel = 0; wheel < WHEEL_COUNT; ++wheel) {
            unsigned int port = ports[wheel];
            drive->wheel_counts[wheel] += drive->config.direction[wheel] * delta[port];
            velocity[port] = delta[port] * drive->config.metres_per_tick / elapsed;
        }
        drive->measured = drive_velocity(&drive->config, velocity);
        const Twist2D delta_pose = {drive->measured.x * elapsed, drive->measured.y * elapsed,
                                   drive->measured.yaw * elapsed};
        const double mid = drive->pose.yaw + delta_pose.yaw / 2.;
        drive->pose.x += cos(mid) * delta_pose.x - sin(mid) * delta_pose.y;
        drive->pose.y += sin(mid) * delta_pose.x + cos(mid) * delta_pose.y;
        drive->pose.yaw = remainder(drive->pose.yaw + delta_pose.yaw, 6.283185307179586);
    } else {
        drive->measured = (Twist2D){0};
        drive_revoke(drive);
    }
    if (now_us - drive->command_us >= timeout_us) {
        drive_revoke(drive);
    }

    double targets[WHEEL_COUNT];
    drive_targets(&drive->config, drive->desired, targets);
    if (valid && drive->armed) {
        for (size_t port = 0; port < WHEEL_COUNT; ++port) {
            const bool wrong_way = fabs(velocity[port]) > .02 && targets[port] * velocity[port] < 0.;
            drive->reversed[port] = wrong_way ? drive->reversed[port] + 1 : 0;
            if (drive->reversed[port] >= 8) {
                drive_revoke(drive);
            }
            // Allow low speeds enough time to produce measurable encoder pulses.
            if (targets[port] == 0. || delta[port] != 0) {
                drive->expected_ticks[port] = drive->still_seconds[port] = 0.;
            } else {
                drive->expected_ticks[port] += fabs(targets[port]) * elapsed / drive->config.metres_per_tick;
                drive->still_seconds[port] += elapsed;
                if (drive->still_seconds[port] >= stall_seconds &&
                    drive->expected_ticks[port] >= stall_expected_ticks) {
                    drive->encoder_fault_ports |= (uint16_t)(1U << port);
                }
            }
        }
        if (drive->encoder_fault_ports) {
            drive_revoke(drive);
        }
    }
    for (size_t port = 0; port < WHEEL_COUNT; ++port) {
        if (!drive->armed || targets[port] == 0.) {
            drive->duty[port] = drive->last_error[port] = drive->older_error[port] = 0.;
            drive->reversed[port] = 0;
            drive->expected_ticks[port] = drive->still_seconds[port] = 0.;
        } else {
            /* Incremental PID, in encoder counts per nominal 10 ms period. */
            const double error = (targets[port] - velocity[port]) * .01 / drive->config.metres_per_tick;
            const double correction = error - drive->last_error[port] + .2 * error +
                .2 * (error - 2. * drive->last_error[port] + drive->older_error[port]);
            drive->duty[port] = clamp(drive->duty[port] + correction, -duty_limit, duty_limit);
            drive->older_error[port] = drive->last_error[port];
            drive->last_error[port] = error;
        }
        port_pwm[port] = (int)lround(drive->duty[port]);
    }
}
