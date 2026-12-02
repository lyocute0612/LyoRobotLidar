#include "drive_core.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const DriveConfig factory = {
    .metres_per_tick = 3.141592653589793 * .08 / 1320.,
    .turn_radius = .18,
    .mecanum = true,
    .wiring = WIRING_FACTORY,
    .direction = {1, 1, 1, 1},
};
static const DriveConfig original = {
    .metres_per_tick = 3.141592653589793 * .08 / 1320.,
    .turn_radius = .18,
    .mecanum = true,
    .wiring = WIRING_ORIGINAL_LYO,
    .direction = {-1, 1, 1, -1},
};

static void close_to(double estimate, double reference, double tolerance)
{
    assert(fabs(estimate - reference) <= tolerance);
}

static void assert_idle(const int pwm[WHEEL_COUNT])
{
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        assert(pwm[i] == 0);
    }
}

static void check_targets(const DriveConfig *config, Twist2D body, const double expected[WHEEL_COUNT])
{
    double port[WHEEL_COUNT];
    drive_targets(config, body, port);
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        close_to(port[i], expected[i], 1e-10);
    }
    /* Feed independent expected signs in M1/M2/M3/M4 order to the encoder model. */
    const Twist2D reported = drive_velocity(config, expected);
    close_to(reported.x, body.x, 1e-10);
    close_to(reported.y, body.y, 1e-10);
    close_to(reported.yaw, body.yaw, 1e-10);
}

static void encoder_order_and_wrap(void)
{
    DriveCore drive;
    int pwm[WHEEL_COUNT];
    drive_init(&drive, original);
    drive_step(&drive, (int32_t[]){100, 100, 100, 100}, .01, 10000, 100, pwm);
    drive_step(&drive, (int32_t[]){111, 79, 69, 141}, .01, 20000, 100, pwm);
    assert(drive.wheel_counts[FRONT_LEFT] == 31);
    assert(drive.wheel_counts[REAR_LEFT] == 11);
    assert(drive.wheel_counts[FRONT_RIGHT] == 41);
    assert(drive.wheel_counts[REAR_RIGHT] == 21);

    drive_init(&drive, factory);
    drive_step(&drive, (int32_t[]){INT32_MAX-2, 0, 0, 0}, .01, 10000, 100, pwm);
    drive_step(&drive, (int32_t[]){INT32_MIN+2, 0, 0, 0}, .01, 20000, 100, pwm);
    assert(drive.wheel_counts[FRONT_LEFT] == 5);
}

static void simulated_run(DriveConfig config, Twist2D target)
{
    DriveCore drive;
    drive_init(&drive, config);
    int pwm[WHEEL_COUNT];
    int32_t raw[WHEEL_COUNT] = {0};
    double speed[WHEEL_COUNT] = {0}, distance[WHEEL_COUNT] = {0};
    drive_step(&drive, raw, .01, 0, 100, pwm);
    drive_command(&drive, (Twist2D){0}, 1000);
    for (unsigned step = 1; step <= 260; ++step) {
        const int64_t stamp = step * 10000;
        if (step % 5 == 1) {
            drive_command(&drive, target, stamp);
        }
        drive_step(&drive, raw, .01, stamp, 100, pwm);
        for (size_t i = 0; i < WHEEL_COUNT; ++i) {
            const double no_load = pwm[i] * .0035;
            speed[i] += .12 * (no_load - speed[i]);
            distance[i] += speed[i] * .01;
            raw[i] = (int32_t)lround(distance[i] / config.metres_per_tick);
        }
    }
    assert(drive.armed);
    close_to(drive.measured.x, target.x, .024);
    close_to(drive.measured.y, target.y, .024);
    close_to(drive.measured.yaw, target.yaw, .07);
    if (target.x > 0) {
        assert(drive.pose.x > .14);
    } else if (target.x < 0) {
        assert(drive.pose.x < -.14);
    }
    if (target.y > 0) {
        assert(drive.pose.y > .14);
    } else if (target.y < 0) {
        assert(drive.pose.y < -.14);
    }
    if (target.yaw > 0) {
        assert(drive.pose.yaw > .37);
    } else if (target.yaw < 0) {
        assert(drive.pose.yaw < -.37);
    }
    for (unsigned step = 261; step <= 285; ++step) {
        drive_step(&drive, raw, .01, step * 10000, 100, pwm);
    }
    assert_idle(pwm);
    assert(!drive.armed);
    drive_command(&drive, target, 2860000);
    drive_step(&drive, raw, .01, 2860000, 100, pwm);
    assert_idle(pwm);
    drive_command(&drive, (Twist2D){0}, 2870000);
    drive_command(&drive, target, 2871000);
    drive_step(&drive, raw, .01, 2871000, 100, pwm);
    assert(drive.armed && (pwm[0] || pwm[1] || pwm[2] || pwm[3]));
    drive_command(&drive, (Twist2D){0}, 2880000);
    drive_step(&drive, raw, .01, 2880000, 100, pwm);
    assert_idle(pwm);
}

static void fail_closed(void)
{
    DriveCore drive;
    int32_t raw[WHEEL_COUNT] = {0};
    int pwm[WHEEL_COUNT];
    drive_init(&drive, factory);
    drive_step(&drive, raw, .01, 0, 100, pwm);
    drive_command(&drive, (Twist2D){.08, 0, 0}, 10000);
    drive_step(&drive, raw, .01, 10000, 100, pwm);
    assert_idle(pwm);
    drive_command(&drive, (Twist2D){0}, 20000);
    drive_command(&drive, (Twist2D){.08, 0, 0}, 21000);
    for (int64_t now = 30000; now <= 100000; now += 10000) {
        raw[0] -= 6;
        drive_step(&drive, raw, .01, now, 100, pwm);
    }
    assert_idle(pwm);
    assert(!drive.armed);
    drive_command(&drive, (Twist2D){0}, 101000);
    drive_command(&drive, (Twist2D){NAN, 0, 0}, 102000);
    drive_step(&drive, raw, .01, 110000, 100, pwm);
    assert_idle(pwm);
    assert(!drive.armed);
    drive_command(&drive, (Twist2D){0}, 115000);
    drive_command(&drive, (Twist2D){.08, 0, 0}, 116000);
    raw[1] += 10000;
    drive_step(&drive, raw, .01, 120000, 100, pwm);
    assert_idle(pwm);
    assert(!drive.armed);
}

int main(void)
{
    check_targets(&factory, (Twist2D){.08, 0, 0}, (double[]){.08,.08,.08,.08});
    check_targets(&original, (Twist2D){.08, 0, 0}, (double[]){.08,-.08,-.08,.08});
    check_targets(&factory, (Twist2D){0, .08, 0}, (double[]){-.08,.08,.08,-.08});
    check_targets(&original, (Twist2D){0, .08, 0}, (double[]){.08,.08,.08,.08});
    check_targets(&factory, (Twist2D){0, 0, .2}, (double[]){-.036,-.036,.036,.036});
    check_targets(&original, (Twist2D){0, 0, .2}, (double[]){-.036,-.036,.036,.036});
    encoder_order_and_wrap();
    for (unsigned profile = 0; profile < 2; ++profile) {
        const DriveConfig config = profile == 0 ? factory : original;
        simulated_run(config, (Twist2D){.08, 0, 0});
        simulated_run(config, (Twist2D){-.08, 0, 0});
        simulated_run(config, (Twist2D){0, .08, 0});
        simulated_run(config, (Twist2D){0, -.08, 0});
        simulated_run(config, (Twist2D){0, 0, .24});
        simulated_run(config, (Twist2D){0, 0, -.24});
    }
    fail_closed();
    puts("PASS port order, encoder direction, forward/strafe/yaw and stop conditions for both wiring profiles");
    return 0;
}
