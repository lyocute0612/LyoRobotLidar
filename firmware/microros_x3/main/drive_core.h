#pragma once

#include <stdbool.h>
#include <stdint.h>

enum { FRONT_LEFT, REAR_LEFT, FRONT_RIGHT, REAR_RIGHT, WHEEL_COUNT };

typedef struct { double x, y, yaw; } Twist2D;

typedef enum { WIRING_FACTORY, WIRING_ORIGINAL_LYO } WheelWiring;

typedef struct {
    double metres_per_tick;
    double turn_radius;
    bool mecanum;
    WheelWiring wiring;
    int direction[WHEEL_COUNT];
} DriveConfig;

typedef struct {
    DriveConfig config;
    int32_t raw_counts[WHEEL_COUNT];
    int64_t wheel_counts[WHEEL_COUNT];
    double duty[WHEEL_COUNT], integral[WHEEL_COUNT], setpoint[WHEEL_COUNT], filtered_speed[WHEEL_COUNT];
    double expected_ticks[WHEEL_COUNT], still_seconds[WHEEL_COUNT];
    double progress_ticks[WHEEL_COUNT];
    double startup_seconds[WHEEL_COUNT];
    unsigned int reversed[WHEEL_COUNT];
    uint16_t encoder_fault_ports;
    Twist2D pose, measured, desired;
    int64_t command_us;
    bool started, armed;
} DriveCore;

void drive_init(DriveCore *drive, DriveConfig config);
void drive_command(DriveCore *drive, Twist2D velocity, int64_t now_us);
void drive_revoke(DriveCore *drive);
void drive_step(DriveCore *drive, const int32_t raw[WHEEL_COUNT], double elapsed,
                int64_t now_us, int duty_limit, int port_pwm[WHEEL_COUNT]);
void drive_targets(const DriveConfig *config, Twist2D body, double port[WHEEL_COUNT]);
Twist2D drive_velocity(const DriveConfig *config, const double port[WHEEL_COUNT]);
void drive_encoder_port_counts(const DriveCore *drive, int64_t ports[WHEEL_COUNT]);
