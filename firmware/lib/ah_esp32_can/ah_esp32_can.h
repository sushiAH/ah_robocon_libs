#ifndef AH_ESP32_CAN_H
#define AH_ESP32_CAN_H

#include <Arduino.h>
#include <ah_control_table.h>
#include <ah_pid_esp.h>
#include <utils.h>

#include <ESP32-TWAI-CAN.hpp>

void init_can(int esp32_id, motor_controller *ctrl);

#endif
