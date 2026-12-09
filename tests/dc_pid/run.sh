#!/bin/bash
# DCモーター版のPID(定常偏差・前送り・ポテンショの範囲制限)とモータードライバの出力をPC上で確かめる
set -e
cd "$(dirname "$0")"
LIB=../../firmware/lib
g++ -O2 -Wall -Wextra -I../dji_sim/stub -I"$LIB/ah_pid_controller" -I"$LIB/ah_motor_driver" -o vel_pid_test \
    vel_pid_test.cpp "$LIB/ah_pid_controller/ah_pid_controller.cpp" "$LIB/ah_motor_driver/ah_motor_output.cpp"
./vel_pid_test
