#pragma once

#include "drive_core.h"

typedef struct {
    Twist2D pose, velocity;
    int64_t counts[WHEEL_COUNT], port_counts[WHEEL_COUNT];
    uint16_t encoder_fault_ports;
} DriveFeedback;

void drive_hw_start(void);
void drive_hw_command(Twist2D velocity, bool revoke);
DriveFeedback drive_hw_feedback(void);
