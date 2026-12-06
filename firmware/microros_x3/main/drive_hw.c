#include "drive_hw.h"

#include <stdlib.h>
#include <string.h>

#include "encoder.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pwm_motor.h"
#include "sdkconfig.h"

#ifndef CONFIG_LYO_MECANUM
#define CONFIG_LYO_MECANUM 0
#endif
#ifndef CONFIG_LYO_WIRING_ORIGINAL
#define CONFIG_LYO_WIRING_ORIGINAL 0
#endif
#ifndef CONFIG_LYO_REVERSE_FL
#define CONFIG_LYO_REVERSE_FL 0
#endif
#ifndef CONFIG_LYO_REVERSE_RL
#define CONFIG_LYO_REVERSE_RL 0
#endif
#ifndef CONFIG_LYO_REVERSE_FR
#define CONFIG_LYO_REVERSE_FR 0
#endif
#ifndef CONFIG_LYO_REVERSE_RR
#define CONFIG_LYO_REVERSE_RR 0
#endif

typedef struct {
    Twist2D velocity;
    int64_t received_us;
    unsigned generation;
    unsigned revoke_generation;
    bool revoke;
} Command;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Command pending;
static DriveFeedback feedback;

static void drive_task(void *unused)
{
    (void)unused;
    DriveCore drive;
    drive_init(&drive, (DriveConfig){
        .metres_per_tick = 3.141592653589793 * CONFIG_LYO_WHEEL_DIAMETER_MM / (1000. * CONFIG_LYO_ENCODER_TICKS),
        .turn_radius = CONFIG_LYO_TURN_RADIUS_MM / 1000.,
        .mecanum = CONFIG_LYO_MECANUM,
        .wiring = CONFIG_LYO_WIRING_ORIGINAL ? WIRING_ORIGINAL_LYO : WIRING_FACTORY,
        .direction = {CONFIG_LYO_REVERSE_FL ? -1 : 1, CONFIG_LYO_REVERSE_RL ? -1 : 1,
                      CONFIG_LYO_REVERSE_FR ? -1 : 1, CONFIG_LYO_REVERSE_RR ? -1 : 1},
    });
    TickType_t deadline = xTaskGetTickCount();
    int64_t previous = esp_timer_get_time();
    unsigned generation = 0;
    unsigned revoke_generation = 0;
    bool idle = true;
    for (;;) {
        int32_t raw[WHEEL_COUNT];
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            raw[i] = Encoder_Get_Count(ENCODER_ID_M1 + i);
        }
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&lock);
        const Command message = pending;
        portEXIT_CRITICAL(&lock);
        if (generation != message.generation) {
            if (revoke_generation != message.revoke_generation || message.revoke) {
                drive_revoke(&drive);
            } else {
                drive_command(&drive, message.velocity, message.received_us);
            }
            generation = message.generation;
            revoke_generation = message.revoke_generation;
        }

        int pwm[WHEEL_COUNT];
        drive_step(&drive, raw, (now - previous) / 1000000., now, PWM_MOTOR_DUTY_TICK_MAX * 3 / 4, pwm);
        previous = now;
        if (pwm[0] || pwm[1] || pwm[2] || pwm[3]) {
            PwmMotor_Set_Speed_All(pwm[0], pwm[1], pwm[2], pwm[3]);
            idle = false;
        } else if (!idle) {
            PwmMotor_Stop(MOTOR_ID_ALL, STOP_COAST);
            idle = true;
        }
        portENTER_CRITICAL(&lock);
        feedback.pose = drive.pose;
        feedback.velocity = drive.measured;
        memcpy(feedback.counts, drive.wheel_counts, sizeof(feedback.counts));
        drive_encoder_port_counts(&drive, feedback.port_counts);
        feedback.encoder_fault_ports = drive.encoder_fault_ports;
        portEXIT_CRITICAL(&lock);
        vTaskDelayUntil(&deadline, pdMS_TO_TICKS(10));
    }
}

void drive_hw_start(void)
{
    Encoder_Init();
    PwmMotor_Init();
    PwmMotor_Stop(MOTOR_ID_ALL, STOP_COAST);
    if (xTaskCreate(drive_task, "lyo_drive", 5120, NULL, 10, NULL) != pdPASS) {
        abort();
    }
}

void drive_hw_command(Twist2D velocity, bool revoke)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    pending = (Command){.velocity = velocity, .received_us = now,
                        .generation = pending.generation + 1,
                        .revoke_generation = pending.revoke_generation + (revoke ? 1 : 0),
                        .revoke = revoke};
    portEXIT_CRITICAL(&lock);
}

DriveFeedback drive_hw_feedback(void)
{
    portENTER_CRITICAL(&lock);
    const DriveFeedback snapshot = feedback;
    portEXIT_CRITICAL(&lock);
    return snapshot;
}
