cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED ENV{LYO_YAHBOOM_VENDOR} OR NOT IS_DIRECTORY "$ENV{LYO_YAHBOOM_VENDOR}/encoder")
    message(FATAL_ERROR "Set LYO_YAHBOOM_VENDOR to the directory made by prepare_vendor.py")
endif()

set(EXTRA_COMPONENT_DIRS "$ENV{LYO_YAHBOOM_VENDOR}")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lyo_microros_x3)
