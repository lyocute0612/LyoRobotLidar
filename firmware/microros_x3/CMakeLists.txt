cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED ENV{LYO_YAHBOOM_VENDOR} OR NOT IS_DIRECTORY "$ENV{LYO_YAHBOOM_VENDOR}/encoder")
    message(FATAL_ERROR "Set LYO_YAHBOOM_VENDOR to the directory made by prepare_vendor.py")
endif()

set(EXTRA_COMPONENT_DIRS "$ENV{LYO_YAHBOOM_VENDOR}")
file(STRINGS "${EXTRA_COMPONENT_DIRS}/micro_ros_espidf_component/colcon.meta" lyo_publisher_pool
     REGEX "RMW_UXRCE_MAX_PUBLISHERS=[0-9]+")
string(REGEX MATCH "RMW_UXRCE_MAX_PUBLISHERS=([0-9]+)" lyo_publisher_limit "${lyo_publisher_pool}")
if(NOT lyo_publisher_limit OR CMAKE_MATCH_1 LESS 7)
    message(FATAL_ERROR "Run the current prepare_vendor.py in a new directory to include the MicroROS health publisher")
endif()
file(STRINGS "${EXTRA_COMPONENT_DIRS}/pwm_motor/pwm_motor.h" lyo_pwm_offset
     REGEX "PWM_MOTOR_DEAD_ZONE[ \t]+\\(0\\)")
if(NOT lyo_pwm_offset)
    message(FATAL_ERROR "Run the current prepare_vendor.py in a new directory to remove the vendor PWM offset")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lyo_microros_x3)
