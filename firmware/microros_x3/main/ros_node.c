#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "battery.h"
#include "beep.h"
#include "drive_hw.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "icm42670p.h"
#include "sdkconfig.h"
#include "serial_link.h"
#include "servo.h"

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rcutils/error_handling.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/u_int16.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/int64_multi_array.h>

static nav_msgs__msg__Odometry odom;
static sensor_msgs__msg__Imu imu;
static std_msgs__msg__UInt16 volts;
static std_msgs__msg__Int64MultiArray ticks, port_ticks;
static int64_t wheel_data[WHEEL_COUNT], port_data[WHEEL_COUNT];

enum { RESTART_NONE, RESTART_SETUP, RESTART_EXECUTOR, RESTART_CLOCK };
static RTC_NOINIT_ATTR uint32_t saved_restart;
static unsigned previous_restart;
static const uint32_t restart_marker = UINT32_C(0x4C594F00);

static void reboot_stopped(unsigned reason)
{
    saved_restart = restart_marker | reason;
    drive_hw_command((Twist2D){0}, true);
    Beep_Off();
    vTaskDelay(pdMS_TO_TICKS(30));
    esp_restart();
}

static void require_ros(rcl_ret_t status)
{
    if (status != RCL_RET_OK) {
        reboot_stopped(RESTART_SETUP);
    }
}

static void on_drive(const void *message)
{
    const geometry_msgs__msg__Twist *command = message;
    drive_hw_command((Twist2D){command->linear.x, command->linear.y, command->angular.z}, false);
}

static void on_beep(const void *message)
{
    const std_msgs__msg__UInt16 *command = message;
    Beep_On_Time(command->data);
}

static void on_servo_s1(const void *message)
{
    const int angle = ((const std_msgs__msg__Int32 *)message)->data;
    Servo_Set_Angle(SERVO_ID_S1, angle < -90 ? -90 : angle > 90 ? 90 : angle);
}

static void on_servo_s2(const void *message)
{
    const int angle = ((const std_msgs__msg__Int32 *)message)->data;
    Servo_Set_Angle(SERVO_ID_S2, angle < -90 ? -90 : angle > 20 ? 20 : angle);
}

static builtin_interfaces__msg__Time ros_time(void)
{
    const int64_t n = rmw_uros_epoch_nanos();
    return (builtin_interfaces__msg__Time){.sec = n / INT64_C(1000000000),
                                          .nanosec = n % INT64_C(1000000000)};
}

static void publish_drive(rcl_publisher_t *odometry, rcl_publisher_t *encoders,
                          rcl_publisher_t *encoder_ports, rcl_publisher_t *encoder_fault)
{
    const DriveFeedback feedback = drive_hw_feedback();
    odom.header.stamp = ros_time();
    odom.pose.pose.position.x = feedback.pose.x;
    odom.pose.pose.position.y = feedback.pose.y;
    odom.pose.pose.orientation.z = sin(feedback.pose.yaw / 2.);
    odom.pose.pose.orientation.w = cos(feedback.pose.yaw / 2.);
    odom.twist.twist.linear.x = feedback.velocity.x;
    odom.twist.twist.linear.y = feedback.velocity.y;
    odom.twist.twist.angular.z = feedback.velocity.yaw;
    memcpy(wheel_data, feedback.counts, sizeof(wheel_data));
    memcpy(port_data, feedback.port_counts, sizeof(port_data));
    const std_msgs__msg__UInt16 fault = {.data = feedback.encoder_fault_ports};
    const rcl_ret_t odom_result = rcl_publish(odometry, &odom, NULL);
    const rcl_ret_t encoder_result = rcl_publish(encoders, &ticks, NULL);
    const rcl_ret_t port_result = rcl_publish(encoder_ports, &port_ticks, NULL);
    const rcl_ret_t fault_result = rcl_publish(encoder_fault, &fault, NULL);
    (void)odom_result;
    (void)encoder_result;
    (void)port_result;
    (void)fault_result;
}

static void publish_imu(rcl_publisher_t *publisher)
{
    float accel[3], gyro[3];
    Icm42670p_Get_Accel_g(accel);
    Icm42670p_Get_Gyro_dps(gyro);
    imu.header.stamp = ros_time();
    // The Yahboom driver's getters already return rad/s and m/s².
    imu.angular_velocity.x = gyro[0];
    imu.angular_velocity.y = gyro[1];
    imu.angular_velocity.z = gyro[2];
    imu.linear_acceleration.x = accel[0];
    imu.linear_acceleration.y = accel[1];
    imu.linear_acceleration.z = accel[2];
    const rcl_ret_t result = rcl_publish(publisher, &imu, NULL);
    (void)result;
}

static void ros_main(void)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t options = rcl_get_zero_initialized_init_options();
    require_ros(rcl_init_options_init(&options, allocator));
    require_ros(rcl_init_options_set_domain_id(&options, CONFIG_LYO_ROS_DOMAIN));
    rmw_init_options_t *rmw = rcl_init_options_get_rmw_init_options(&options);
    if (rmw == NULL || !serial_link_install(rmw)) {
        reboot_stopped(RESTART_SETUP);
    }
    while (rmw_uros_ping_agent_options(100, 1, rmw) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    rclc_support_t support;
    require_ros(rclc_support_init_with_options(&support, 0, NULL, &options, &allocator));
    if (rmw_uros_sync_session(800) != RMW_RET_OK) {
        reboot_stopped(RESTART_CLOCK);
    }
    rcl_node_t node = rcl_get_zero_initialized_node();
    require_ros(rclc_node_init_default(&node, "YB_Car_Node", "", &support));
    rcl_publisher_t odometry, encoders, encoder_ports, encoder_fault, inertial, battery, health;
    require_ros(rclc_publisher_init_default(&odometry, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom_raw"));
    require_ros(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odometry), 20));
    require_ros(rclc_publisher_init_best_effort(&encoders, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64MultiArray), "wheel_encoders"));
    require_ros(rclc_publisher_init_best_effort(&encoder_ports, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64MultiArray), "wheel_encoder_ports"));
    require_ros(rclc_publisher_init_best_effort(&encoder_fault, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16), "encoder_fault_ports"));
    require_ros(rclc_publisher_init_best_effort(&inertial, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu"));
    require_ros(rclc_publisher_init_best_effort(&battery, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16), "battery"));
    require_ros(rclc_publisher_init_best_effort(&health, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64MultiArray), "microros_health"));

    rcl_subscription_t drive_sub, beep_sub, servo1_sub, servo2_sub;
    require_ros(rclc_subscription_init_default(&drive_sub, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    require_ros(rclc_subscription_init_default(&beep_sub, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16), "beep"));
    require_ros(rclc_subscription_init_default(&servo1_sub, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "servo_s1"));
    require_ros(rclc_subscription_init_default(&servo2_sub, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "servo_s2"));
    geometry_msgs__msg__Twist drive_message = {0};
    std_msgs__msg__UInt16 beep_message = {0};
    std_msgs__msg__Int32 servo1_message = {0}, servo2_message = {0};
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    require_ros(rclc_executor_init(&executor, &support.context, 4, &allocator));
    require_ros(rclc_executor_add_subscription(&executor, &drive_sub, &drive_message, on_drive, ON_NEW_DATA));
    require_ros(rclc_executor_add_subscription(&executor, &beep_sub, &beep_message, on_beep, ON_NEW_DATA));
    require_ros(rclc_executor_add_subscription(&executor, &servo1_sub, &servo1_message, on_servo_s1, ON_NEW_DATA));
    require_ros(rclc_executor_add_subscription(&executor, &servo2_sub, &servo2_message, on_servo_s2, ON_NEW_DATA));

    if (!nav_msgs__msg__Odometry__init(&odom) || !sensor_msgs__msg__Imu__init(&imu) ||
        !rosidl_runtime_c__String__assign(&odom.header.frame_id, "odom_frame") ||
        !rosidl_runtime_c__String__assign(&odom.child_frame_id, "base_footprint") ||
        !rosidl_runtime_c__String__assign(&imu.header.frame_id, "imu_frame")) {
        reboot_stopped(RESTART_SETUP);
    }
    ticks.data.data = wheel_data;
    ticks.data.size = ticks.data.capacity = WHEEL_COUNT;
    port_ticks.data.data = port_data;
    port_ticks.data.size = port_ticks.data.capacity = WHEEL_COUNT;
    odom.pose.covariance[0] = odom.pose.covariance[7] = odom.pose.covariance[35] = .02;
    odom.twist.covariance[0] = odom.twist.covariance[7] = odom.twist.covariance[35] = .02;
    imu.orientation.w = 1.;
    imu.orientation_covariance[0] = -1.;

    int64_t next_odom = 0, next_imu = 0, next_battery = 0, next_health = 0;
    int64_t next_sync = esp_timer_get_time() + 10000000;
    int64_t executor_failed_since = -1;
    unsigned spin_errors = 0, clock_errors = 0, sync_failures = 0;
    const esp_reset_reason_t reset_reason = esp_reset_reason();
    for (;;) {
        const rcl_ret_t status = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
        const int64_t now = esp_timer_get_time();
        if (status != RCL_RET_OK && status != RCL_RET_TIMEOUT) {
            spin_errors++;
            if (executor_failed_since < 0) {
                executor_failed_since = now;
                drive_hw_command((Twist2D){0}, true);
            } else if (now - executor_failed_since >= 1000000) {
                reboot_stopped(RESTART_EXECUTOR);
            }
            rcutils_reset_error();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        executor_failed_since = -1;
        if (now >= next_odom) {
            publish_drive(&odometry, &encoders, &encoder_ports, &encoder_fault);
            next_odom = now + 40000;
        }
        if (now >= next_imu) {
            // The sensor driver initializes asynchronously and returns -1 on failure.
            if (Icm42670p_Start_OK() > 0) {
                publish_imu(&inertial);
            }
            next_imu = now + 40000;
        }
        if (now >= next_battery) {
            double voltage = Battery_Get_Voltage();
            if (isfinite(voltage) && voltage >= 0. && voltage <= 30.) {
                volts.data = (unsigned)lround(voltage * 10.);
                const rcl_ret_t result = rcl_publish(&battery, &volts, NULL);
                (void)result;
            }
            next_battery = now + 50000;
        }
        if (now >= next_health) {
            int64_t health_values[] = {reset_reason, now / 1000, Icm42670p_Start_OK(), spin_errors,
                                       clock_errors, previous_restart};
            const std_msgs__msg__Int64MultiArray report = {
                .data = {health_values, sizeof(health_values) / sizeof(health_values[0]),
                          sizeof(health_values) / sizeof(health_values[0])},
            };
            const rcl_ret_t health_result = rcl_publish(&health, &report, NULL);
            (void)health_result;
            next_health = now + 1000000;
        }
        if (now >= next_sync) {
            if (rmw_uros_sync_session(100) == RMW_RET_OK) {
                sync_failures = 0;
                next_sync = now + 10000000;
            } else {
                clock_errors++;
                drive_hw_command((Twist2D){0}, true);
                if (++sync_failures >= 3) {
                    reboot_stopped(RESTART_CLOCK);
                }
                next_sync = now + 1000000;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void app_main(void)
{
    if (esp_reset_reason() == ESP_RST_SW && (saved_restart & ~UINT32_C(0xFF)) == restart_marker) {
        previous_restart = saved_restart & UINT32_C(0xFF);
    }
    saved_restart = 0;
    drive_hw_start();
    Beep_Init();
    Servo_Init();
    Battery_Init();
    Icm42670p_Init();
    ros_main();
}
