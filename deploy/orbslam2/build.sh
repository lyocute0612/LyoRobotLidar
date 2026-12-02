#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
work=$(realpath -m -- "${1:?Pass the Lyo ORB-SLAM2 working directory}")
mkdir -p -- "$work"
source_tree="$work/source"
revision=fa2c344f5821bbc2ae2775dc4de6c66a4ed3261d
if [ ! -e "$source_tree" ]; then
    git clone --no-checkout https://github.com/pfedom/orb_slam_2_ros2.git "$source_tree"
    git -C "$source_tree" checkout --detach "$revision"
fi
test "$(git -C "$source_tree" rev-parse HEAD)" = "$revision"
sed -i -e '\|^#include <ros/ros.h>$|d' -e '\|^#include <sensor_msgs/CameraInfo.h>$|d' \
    "$source_tree/orb_slam2/include/Tracking.h"
system_header="$source_tree/orb_slam2/include/System.h"
system_source="$source_tree/orb_slam2/src/System.cc"
if ! grep -Fq 'MapResetCount()' "$system_header"; then
    sed -i '/^    int GetTrackingState();$/a\    unsigned int MapResetCount() const { return mMapResetCount; }' "$system_header"
    sed -i '/^    bool mbReset;$/a\    unsigned int mMapResetCount = 0;' "$system_header"
fi
if ! grep -Fq '++mMapResetCount;' "$system_source"; then
    sed -i '/^        mpTracker->Reset();$/a\        ++mMapResetCount;' "$system_source"
fi
for component in DBoW2 g2o; do
    cmake_file="$source_tree/orb_slam2/Thirdparty/$component/CMakeLists.txt"
    sed -i "s@\${PROJECT_SOURCE_DIR}/orb_slam2/Thirdparty/$component@\${CMAKE_CURRENT_SOURCE_DIR}@g" "$cmake_file"
done
cmake -S "$here" -B "$work/build" -D "ORB_ROOT=$source_tree/orb_slam2" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/build" -j "${LYO_ORB_BUILD_JOBS:-3}"
