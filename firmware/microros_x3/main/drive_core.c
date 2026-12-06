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
/* At crawl speed, a brief load step need not mean a failed encoder. Keep the
 * original 350 ms bound at >=12 cm/s; allow at most 200 ms more below 5 cm/s. */
static const double crawl_grace_seconds = .20;
static const double max_linear = .25;
static const double max_lateral = .12;
static const double max_wheel_speed = .30;
static const double wheel_acceleration = .55;
static const double pwm_slew = 750.;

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
    velocity.y = clamp(velocity.y, -max_lateral, max_lateral);
    const double norm = hypot(velocity.x, velocity.y);
    const double scale = norm > max_linear ? max_linear / norm : 1.;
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
    double peak = max_wheel_speed;
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        peak = fmax(peak, fabs(wheel[i]));
    }
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        port[ports[i]] = config->direction[i] * wheel[i] * (max_wheel_speed / peak);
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
            const bool reversing = drive->setpoint[port] * targets[port] < 0.;
            if (targets[port] == 0. || reversing) {
                drive->progress_ticks[port] = 0.;
                drive->expected_ticks[port] = drive->still_seconds[port] = 0.;
            } else {
                const double direction = copysign(1., targets[port]);
                drive->progress_ticks[port] = fmax(0., drive->progress_ticks[port] + direction * delta[port]);
                drive->expected_ticks[port] += fabs(drive->setpoint[port]) * elapsed / drive->config.metres_per_tick;
                drive->still_seconds[port] += elapsed;
                if (drive->progress_ticks[port] >= 2.) {
                    drive->expected_ticks[port] = drive->still_seconds[port] = 0.;
                    drive->progress_ticks[port] = 0.;
                }
                const double grace = crawl_grace_seconds * clamp((.12 - fabs(targets[port])) / .07, 0., 1.);
                if (drive->still_seconds[port] >= stall_seconds + grace &&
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
            drive->startup_seconds[port] = 0.;
            drive->duty[port] = drive->integral[port] = drive->setpoint[port] = drive->filtered_speed[port] = 0.;
            drive->reversed[port] = 0;
            drive->expected_ticks[port] = drive->still_seconds[port] = 0.;
            drive->progress_ticks[port] = 0.;
        } else {
            const double direction = copysign(1., targets[port]);
            if (drive->setpoint[port] * direction < 0.) {
                drive->startup_seconds[port] = 0.;
                drive->duty[port] = drive->integral[port] = drive->setpoint[port] = 0.;
            }
            const double ramp = wheel_acceleration * elapsed;
            drive->setpoint[port] += clamp(targets[port] - drive->setpoint[port], -ramp, ramp);
            drive->filtered_speed[port] += elapsed / (.025 + elapsed) *
                (velocity[port] - drive->filtered_speed[port]);
            const double speed = fabs(drive->setpoint[port]);
            drive->startup_seconds[port] += elapsed;
            const double error = (speed - direction * drive->filtered_speed[port]) *
                .01 / drive->config.metres_per_tick;
            /* Fade in friction compensation, then trim from measured wheel speed. */
            const double low_speed = clamp((.12 - speed) / .08, 0., 1.);
            const double feedforward = 73. * fmin(speed / .045, 1.) + 240. * speed -
                100. * fmax(speed - .15, 0.);
            const double high_speed = clamp((speed - .12) / .13, 0., 1.);
            const double integral_gain = .12 + .04 * high_speed + 1.08 * low_speed;
            const double next_integral = clamp(drive->integral[port] + integral_gain * error * elapsed / .01,
                                                -duty_limit, duty_limit);
            const double proportional = (2.2 + 2. * high_speed + 3. * low_speed) * error;
            const double candidate = feedforward + proportional + next_integral;
            const bool winding_up_stall = drive->still_seconds[port] >= .20 && error > 0.;
            if (!winding_up_stall && ((candidate >= 0. && candidate <= duty_limit) ||
                (candidate < 0. && error > 0.) || (candidate > duty_limit && error < 0.))) {
                drive->integral[port] = next_integral;
            }
            double output = feedforward + proportional + drive->integral[port];
            /* One short breakaway assist per start. Stop and stall checks still take priority. */
            if (speed >= .015 && drive->startup_seconds[port] <= .22 &&
                direction * drive->filtered_speed[port] < .015) {
                output = fmax(output, 160.);
            }
            const double request = direction * clamp(output, 0., duty_limit);
            const double slew = pwm_slew * elapsed;
            drive->duty[port] += clamp(request - drive->duty[port], -slew, slew);
        }
        port_pwm[port] = (int)lround(drive->duty[port]);
    }
}
