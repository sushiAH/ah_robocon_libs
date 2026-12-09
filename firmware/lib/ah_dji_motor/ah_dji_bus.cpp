#include <Arduino.h>
#include <driver/twai.h>

#include <ah_dji_bus.h>

#define DJI_TASK_PRIORITY 5
#define DJI_TASK_STACK 4096
#define DJI_CONTROL_PERIOD_MS 1
#define DJI_RX_QUEUE_LEN 32
#define DJI_TX_QUEUE_LEN 8
#define DJI_DT_MIN 0.0005f
#define DJI_DT_MAX 0.01f

static struct dji_motor *bus_motors[DJI_MAX_MOTORS];
static SemaphoreHandle_t bus_mutex = NULL;

// 共有変数を守るミューテックスを取る(初期化前は何もしない)
void dji_lock()
{
    if (bus_mutex != NULL) {
        xSemaphoreTake(bus_mutex, portMAX_DELAY);
    }
}

// 共有変数を守るミューテックスを返す
void dji_unlock()
{
    if (bus_mutex != NULL) {
        xSemaphoreGive(bus_mutex);
    }
}

// 受信キューのフィードバックをすべて読み、該当するモーターに書き込む
static void receive_feedback(uint32_t now_ms)
{
    twai_message_t msg;
    while (twai_receive(&msg, 0) == ESP_OK) {
        int index = (int)msg.identifier - DJI_FEEDBACK_BASE_ID - 1;
        if (msg.extd || msg.data_length_code != 8 || index < 0 || index >= DJI_MAX_MOTORS) {
            continue;
        }
        if (bus_motors[index] != NULL) {
            dji_parse_feedback(msg.data, now_ms, &bus_motors[index]->fb);
        }
    }
}

// 4台分の電流指令を1フレームにして送る
static void send_current_frame(uint32_t identifier, const int16_t *currents)
{
    twai_message_t msg = {};
    msg.identifier = identifier;
    msg.extd = 0;
    msg.data_length_code = 8;
    dji_pack_currents(currents, msg.data);
    twai_transmit(&msg, 0);
}

// ID 1〜4 と 5〜8 の電流指令を、登録されているモーターがある方だけ送る
static void send_currents()
{
    int16_t low[4] = {0, 0, 0, 0};
    int16_t high[4] = {0, 0, 0, 0};
    int has_low = 0;
    int has_high = 0;
    for (int i = 0; i < 4; i++) {
        if (bus_motors[i] != NULL) {
            low[i] = bus_motors[i]->output_current;
            has_low = 1;
        }
        if (bus_motors[i + 4] != NULL) {
            high[i] = bus_motors[i + 4]->output_current;
            has_high = 1;
        }
    }
    if (has_low) {
        send_current_frame(DJI_COMMAND_ID_LOW, low);
    }
    if (has_high) {
        send_current_frame(DJI_COMMAND_ID_HIGH, high);
    }
}

// バスオフになっていたら復帰させ、止まっていたら再開する
static void recover_bus()
{
    twai_status_info_t status;
    if (twai_get_status_info(&status) != ESP_OK) {
        return;
    }
    if (status.state == TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
    } else if (status.state == TWAI_STATE_STOPPED) {
        twai_start();
    }
}

// 経過時間[s]を計算し、極端な値は範囲内に収める
static float calc_dt(uint32_t now_us, uint32_t pre_us)
{
    float dt = (now_us - pre_us) / 1000000.0f;
    if (dt < DJI_DT_MIN) {
        return DJI_DT_MIN;
    }
    if (dt > DJI_DT_MAX) {
        return DJI_DT_MAX;
    }
    return dt;
}

// 1msごとに受信・全モーターの制御計算・電流送信・バス状態の確認を行うタスク
static void control_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t period = pdMS_TO_TICKS(DJI_CONTROL_PERIOD_MS);
    if (period == 0) {
        period = 1;
    }
    uint32_t pre_us = micros();
    while (1) {
        uint32_t now_us = micros();
        float dt = calc_dt(now_us, pre_us);
        pre_us = now_us;
        dji_lock();
        receive_feedback(millis());
        for (int i = 0; i < DJI_MAX_MOTORS; i++) {
            if (bus_motors[i] != NULL) {
                dji_update_control(bus_motors[i], millis(), dt);
            }
        }
        send_currents();
        dji_unlock();
        recover_bus();
        vTaskDelayUntil(&last_wake, period);
    }
}

// TWAIを1Mbps・全ID受信で開始し、ミューテックスと制御タスクを作る
int dji_bus_init(int tx_pin, int rx_pin)
{
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)tx_pin, (gpio_num_t)rx_pin, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    g_config.rx_queue_len = DJI_RX_QUEUE_LEN;
    g_config.tx_queue_len = DJI_TX_QUEUE_LEN;
    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        return 1;
    }
    if (twai_start() != ESP_OK) {
        return 1;
    }
    bus_mutex = xSemaphoreCreateMutex();
    xTaskCreate(control_task, "dji_control", DJI_TASK_STACK, NULL, DJI_TASK_PRIORITY, NULL);
    return 0;
}

// ESCのID(1〜8)の位置にモーターを登録する
int dji_bus_add_motor(struct dji_motor *m)
{
    if (m->esc_id < 1 || m->esc_id > DJI_MAX_MOTORS) {
        return 1;
    }
    dji_lock();
    bus_motors[m->esc_id - 1] = m;
    dji_unlock();
    return 0;
}
