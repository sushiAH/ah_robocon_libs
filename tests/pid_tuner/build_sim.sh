#!/bin/bash
# 模擬ボードの共有ライブラリ(libboard_sim.so)をビルドする
set -e
cd "$(dirname "$0")"
LIB=../../firmware/lib
g++ -O2 -shared -fPIC -Wall -I../dji_sim/stub -I"$LIB/ah_dji_motor" -I"$LIB/ah_esp32_25625" \
    -I"$LIB/ah_pid_controller" -I"$LIB/ah_motor_driver" -I"$LIB/operating_mode" -I"$LIB/ah_control_table" -o libboard_sim.so \
    board_sim.cpp ../dji_sim/motor_model.cpp "$LIB/ah_dji_motor/ah_dji_motor.cpp" \
    "$LIB/ah_esp32_25625/ah_dji_table.cpp" "$LIB/ah_pid_controller/ah_pid_controller.cpp" \
    "$LIB/ah_motor_driver/ah_motor_output.cpp"
