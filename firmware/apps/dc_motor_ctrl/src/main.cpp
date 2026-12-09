#include <Arduino.h>
#include <WiFi.h>
#include <ah_esp32_can.h>
#include <ah_pid_esp.h>

const int ESP32_ID = 0x050;

const int MOTOR_COUNT = 4;
const int MAX_OUTPUT_PWM = 1000;
const int MAX_I_VALUE = 1000;
const int ENC_RESOLUTION = 2048;
const int PID_PERIOD_MS = 10;

const struct motor_config MOTOR_CONFIG[MOTOR_COUNT] = {
    {.driver = DRIVER_CYTRON, .pwm_a = 32, .pwm_b = 33, .enc_a = 23, .enc_b = 19, .potentio = 35, .air = 33},
    {.driver = DRIVER_CYTRON, .pwm_a = 26, .pwm_b = 25, .enc_a = 18, .enc_b = 17, .potentio = 34, .air = 25},
    {.driver = DRIVER_CYTRON, .pwm_a = 27, .pwm_b = 14, .enc_a = 16, .enc_b = 21, .potentio = 36, .air = 14},
    {.driver = DRIVER_CYTRON, .pwm_a = 12, .pwm_b = 13, .enc_a = 2, .enc_b = 15, .potentio = 37, .air = 13},
};

// WiFiとBluetoothを停止する
void disable_wifi()
{
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    btStop();
}

motor_controller motor[MOTOR_COUNT];

// MOTOR_CONFIG のドライバとピンで4モーター分のPIDタスクを起動し、CAN受信タスクを起動する
void setup()
{
    Serial.begin(921600);
    disable_wifi();

    for (int i = 0; i < MOTOR_COUNT; i++) {
        init_motor_controller(MAX_OUTPUT_PWM, MAX_I_VALUE, ENC_RESOLUTION, PID_PERIOD_MS, i, &MOTOR_CONFIG[i], &motor[i]);
    }

    init_can(ESP32_ID, motor);
}

// Arduinoのloopタスクを削除する
void loop()
{

    vTaskDelete(NULL);

}
