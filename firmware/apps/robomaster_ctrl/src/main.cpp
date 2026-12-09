#include <Arduino.h>
#include <WiFi.h>
#include <ah_esp32_25625.h>

const int ESP32_ID = 0x010;

const int DJI_TX_PIN = 5;
const int DJI_RX_PIN = 4;

const struct mcp2515_pins PC_CAN_PINS = {
    .cs = 17,
    .sck = 18,
    .miso = 19,
    .mosi = 23,
    .int_pin = 14,
    .reset = 12,
};

struct dji_motor motor_1;
struct dji_motor motor_2;
struct dji_motor motor_3;
struct dji_motor motor_4;

struct dji_motor *motors[DJI_PC_MOTOR_COUNT] = {&motor_1, &motor_2, &motor_3, &motor_4};

// WiFiとBluetoothを停止する
void disable_wifi()
{
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    btStop();
}

// 4台のモーターを初期化してDJI側のCANを開始し、PC側のCAN受信タスクを起動する
void setup()
{
    Serial.begin(921600);
    disable_wifi();

    dji_init_motor(1, DJI_M3508, &motor_1);
    dji_init_motor(2, DJI_M3508, &motor_2);
    dji_init_motor(3, DJI_M3508, &motor_3);
    dji_init_motor(4, DJI_M3508, &motor_4);

    if (dji_bus_init(DJI_TX_PIN, DJI_RX_PIN) != 0) {
        Serial.println("DJI CAN init failed");
    }
    for (int i = 0; i < DJI_PC_MOTOR_COUNT; i++) {
        dji_bus_add_motor(motors[i]);
    }

    int err = init_can(ESP32_ID, &PC_CAN_PINS, motors);
    if (err != 0) {
        Serial.printf("PC CAN init failed: %d\n", err);
    }
}

// Arduinoのloopタスクを削除する
void loop()
{
    vTaskDelete(NULL);
}
