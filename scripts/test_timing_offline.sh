#!/usr/bin/env bash
# Linux 本机时间对齐回归。仅依赖 C++17、OpenCV、Eigen、yaml-cpp、fmt、GoogleTest 和伪终端。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
cal=QYG-open-cv-calibration
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
# 标定仓库独立构建的副本必须与 ROS 主工程同步。
cmp src/rm_utils/include/rm_utils/time_synchronizer.hpp "$cal/standalone/rm_utils/time_synchronizer.hpp"
read -r -a cflags <<< "$(pkg-config --cflags opencv4 eigen3 yaml-cpp fmt gtest_main)"
read -r -a libs <<< "$(pkg-config --libs opencv4 eigen3 yaml-cpp fmt gtest_main)"
"${CXX:-c++}" -std=c++17 -O1 -pthread -Isrc/rm_utils/include -I"$cal/include" "${cflags[@]}" \
    src/rm_utils/test/test_time_synchronizer.cpp \
    "$cal"/src/{config_manager,handeye_result,qd_protocol,serial_driver,time_shift_calibrator,uart_transporter}.cpp \
    "$cal"/tests/unit/test_{hik_timestamp,qd_protocol,serial_driver_shutdown,time_shift_calibrator}.cpp \
    "${libs[@]}" -lutil -o "$work/test_timing"
"$work/test_timing" "$@"
