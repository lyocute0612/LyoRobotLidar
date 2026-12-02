idf_component_register(
    SRCS "drive_core.c" "drive_hw.c" "serial_link.c" "ros_node.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer encoder pwm_motor icm42670p battery beep servo micro_ros_espidf_component
)
