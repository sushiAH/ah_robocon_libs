#!/bin/bash
# DJIモーター制御のシミュレーションテストをPC上でビルドして実行する
set -e
cd "$(dirname "$0")"
LIB=../../firmware/lib
g++ -O2 -Wall -Wextra -Istub -I"$LIB/ah_dji_motor" -I"$LIB/ah_esp32_25625" -I"$LIB/ah_pid_controller" \
    -I"$LIB/operating_mode" -I"$LIB/ah_control_table" -o sim_test \
    sim_test.cpp motor_model.cpp "$LIB/ah_dji_motor/ah_dji_motor.cpp" "$LIB/ah_esp32_25625/ah_dji_table.cpp" \
    "$LIB/ah_pid_controller/ah_pid_controller.cpp"
./sim_test
