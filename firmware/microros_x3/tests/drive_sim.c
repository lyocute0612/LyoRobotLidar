#include "drive_core.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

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
    int64_t ports[WHEEL_COUNT];
    drive_init(&drive, original);
    drive_step(&drive, (int32_t[]){100, 100, 100, 100}, .01, 10000, 100, pwm);
    drive_step(&drive, (int32_t[]){111, 79, 69, 141}, .01, 20000, 100, pwm);
    assert(drive.wheel_counts[FRONT_LEFT] == 31);
    assert(drive.wheel_counts[REAR_LEFT] == 11);
    assert(drive.wheel_counts[FRONT_RIGHT] == 41);
    assert(drive.wheel_counts[REAR_RIGHT] == 21);
    drive_encoder_port_counts(&drive, ports);
    assert(ports[0] == 11 && ports[1] == -21 && ports[2] == -31 && ports[3] == 41);

    drive_init(&drive, factory);
    drive_step(&drive, (int32_t[]){INT32_MAX-2, 0, 0, 0}, .01, 10000, 100, pwm);
    drive_step(&drive, (int32_t[]){INT32_MIN+2, 0, 0, 0}, .01, 20000, 100, pwm);
    assert(drive.wheel_counts[FRONT_LEFT] == 5);
    drive_encoder_port_counts(&drive, ports);
    assert(ports[0] == 5 && ports[1] == 0 && ports[2] == 0 && ports[3] == 0);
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

static void encoder_stall(DriveConfig config, unsigned stalled_port)
{
    DriveCore drive;
    int pwm[WHEEL_COUNT];
    int32_t raw[WHEEL_COUNT] = {0};
    double distance[WHEEL_COUNT] = {0}, targets[WHEEL_COUNT];
    const Twist2D target = {.x = .08};
    drive_targets(&config, target, targets);
    drive_init(&drive, config);
    drive_step(&drive, raw, .01, 0, 100, pwm);
    drive_command(&drive, (Twist2D){0}, 0);
    for (unsigned step = 1; step <= 60; ++step) {
        const int64_t stamp = step * 10000;
        if (step % 5 == 1) {
            drive_command(&drive, target, stamp);
        }
        for (unsigned port = 0; port < WHEEL_COUNT; ++port) {
            if (port != stalled_port) {
                distance[port] += targets[port] * .01;
                raw[port] = (int32_t)lround(distance[port] / config.metres_per_tick);
            }
        }
        drive_step(&drive, raw, .01, stamp, 100, pwm);
        if (step < 35) {
            assert(drive.armed && !drive.encoder_fault_ports);
        }
    }
    assert(drive.encoder_fault_ports == (1U << stalled_port));
    assert(!drive.armed);
    assert_idle(pwm);
    drive_command(&drive, (Twist2D){0}, 610000);
    drive_command(&drive, target, 620000);
    drive_step(&drive, raw, .01, 620000, 100, pwm);
    assert(!drive.armed);
    assert_idle(pwm);
}

static void sparse_encoder_pulses(void)
{
    DriveCore drive;
    int pwm[WHEEL_COUNT];
    int32_t raw[WHEEL_COUNT] = {0};
    const Twist2D target = {.x = .001};
    drive_init(&drive, factory);
    drive_step(&drive, raw, .01, 0, 100, pwm);
    drive_command(&drive, (Twist2D){0}, 0);
    for (unsigned step = 1; step <= 180; ++step) {
        const int64_t stamp = step * 10000;
        if (step % 5 == 1) {
            drive_command(&drive, target, stamp);
        }
        const int32_t count = (int32_t)(target.x * step * .01 / factory.metres_per_tick);
        for (unsigned port = 0; port < WHEEL_COUNT; ++port) {
            raw[port] = count;
        }
        drive_step(&drive, raw, .01, stamp, 100, pwm);
        assert(drive.armed && !drive.encoder_fault_ports);
    }
    assert(drive.wheel_counts[0] > 0);
}

static void load_step(double speed, unsigned pause_steps, bool jitter, bool expect_fault, bool stop_early)
{
    DriveCore drive;
    int pwm[WHEEL_COUNT];
    int32_t raw[WHEEL_COUNT] = {0};
    double distance[WHEEL_COUNT] = {0};
    drive_init(&drive, factory);
    drive_step(&drive, raw, .01, 0, 300, pwm);
    drive_command(&drive, (Twist2D){0}, 0);
    for (unsigned step = 1; step <= 180; ++step) {
        const int64_t stamp = step * 10000;
        const bool stopped = stop_early && step >= 110;
        if (step % 5 == 1 || stopped) {
            drive_command(&drive, (Twist2D){.x = stopped ? 0. : speed}, stamp);
        }
        for (unsigned port = 0; port < WHEEL_COUNT; ++port) {
            const bool paused = port == 1 && step > 80 && step <= 80 + pause_steps;
            if (!paused) {
                distance[port] += speed * .01;
            }
            raw[port] = (int32_t)lround(distance[port] / factory.metres_per_tick);
            if (paused && jitter) {
                raw[port] += step % 2; // +/- one tick must not mask a blocked wheel.
            }
        }
        drive_step(&drive, raw, .01, stamp, 300, pwm);
        if (stopped || drive.encoder_fault_ports) {
            assert_idle(pwm);
        }
        if (speed >= .12 && step >= 117) {
            assert(drive.encoder_fault_ports == 2);
        }
    }
    assert(drive.encoder_fault_ports == (expect_fault ? 2 : 0));
    if (expect_fault) {
        assert(!drive.armed);
    }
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

static void smooth_launch_and_stop(double request)
{
    DriveCore drive;
    drive_init(&drive, factory);
    int32_t raw[WHEEL_COUNT] = {0};
    int pwm[WHEEL_COUNT], previous = 0;
    double speed = 0., distance = 0.;
    drive_step(&drive, raw, .01, 0, 300, pwm);
    drive_command(&drive, (Twist2D){0}, 0);
    for (unsigned step = 1; step <= 250; ++step) {
        const int64_t stamp = step * 10000;
        if (step % 5 == 1) {
            drive_command(&drive, (Twist2D){.x = request}, stamp);
        }
        drive_step(&drive, raw, .01, stamp, 300, pwm);
        assert(pwm[0] >= 0 && pwm[0] <= 300);
        assert(abs(pwm[0] - previous) <= 8);
        previous = pwm[0];
        const double target_speed = fmax(0., pwm[0] - 64.) * .0035;
        speed += .12 * (target_speed - speed);
        distance += speed * .01;
        for (unsigned port = 0; port < WHEEL_COUNT; ++port) {
            raw[port] = (int32_t)lround(distance / factory.metres_per_tick);
        }
    }
    assert(drive.armed && drive.encoder_fault_ports == 0);
    close_to(drive.measured.x, fmin(request, .25), .022);
    drive_command(&drive, (Twist2D){0}, 2510000);
    drive_step(&drive, raw, .01, 2510000, 300, pwm);
    assert_idle(pwm);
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
        for (unsigned port = 0; port < WHEEL_COUNT; ++port) {
            encoder_stall(config, port);
        }
    }
    sparse_encoder_pulses();
    load_step(.05, 40, false, false, false);
    load_step(.05, 65, false, true, false);
    load_step(.05, 65, true, true, false);
    load_step(.15, 40, false, true, false);
    load_step(.05, 65, false, false, true);
    fail_closed();
    smooth_launch_and_stop(.05);
    smooth_launch_and_stop(.15);
    smooth_launch_and_stop(.20);
    smooth_launch_and_stop(.25);
    smooth_launch_and_stop(.40);
    puts("PASS two wiring profiles, motion, loss of commands and a latched stop on every stalled encoder port");
    return 0;
}
