#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include <utils.h>

#include <ah_esp32_25625.h>

#define PC_CAN_SPI_CLOCK 8000000
#define PC_CAN_TASK_STACK 4096
#define PC_CAN_TASK_PRIORITY 4
#define PC_CAN_ID_MASK 0x7FC
#define PC_CAN_REPLY_DLC 4

#define MCP2515_CMD_WRITE 0x02
#define MCP2515_CANINTE_ADDR 0x2B
#define MCP2515_RX_INTERRUPTS 0x03

static MCP2515 *mcp2515 = NULL;
static struct mcp2515_pins pc_pins;
static struct dji_motor **pc_motors = NULL;
static TaskHandle_t pc_task = NULL;

// int32の値をリトルエンディアン4バイトにしてPCへ送信する
static void send_frame(uint32_t can_id, int32_t value)
{
    struct can_frame frame;

    frame.can_id = can_id;
    frame.can_dlc = PC_CAN_REPLY_DLC;
    from_int32_to_bytes(value, frame.data);
    mcp2515->sendMessage(&frame);
}

// MCP2515のINTピン立ち下がりで受信タスクを起こす
static void IRAM_ATTR mcp2515_isr()
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(pc_task, &woken);
    if (woken) {
        portYIELD_FROM_ISR();
    }
}

// 受信バッファが空になるまでPCからのフレームを処理し、読み出し要求には返信する
static void process_frames()
{
    struct can_frame frame;
    uint32_t reply_id = 0;
    int32_t reply_value = 0;

    while (mcp2515->readMessage(&frame) == MCP2515::ERROR_OK) {
        if (dji_handle_pc_frame(frame.can_id, frame.data, frame.can_dlc, pc_motors, &reply_id, &reply_value)) {
            send_frame(reply_id, reply_value);
        }
    }
}

// 割り込みを待ってPCからのフレームを処理し続けるタスク
static void can_receive_task(void *pvParameters)
{
    while (1) {
        if (digitalRead(pc_pins.int_pin) == HIGH) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        } else {
            ulTaskNotifyTake(pdTRUE, 0);
        }
        process_frames();
    }
}

// MCP2515の割り込みを受信の2種類だけにして、エラー割り込みでINTピンが張り付かないようにする
static void enable_rx_interrupts_only()
{
    SPI.beginTransaction(SPISettings(PC_CAN_SPI_CLOCK, MSBFIRST, SPI_MODE0));
    digitalWrite(pc_pins.cs, LOW);
    SPI.transfer(MCP2515_CMD_WRITE);
    SPI.transfer(MCP2515_CANINTE_ADDR);
    SPI.transfer(MCP2515_RX_INTERRUPTS);
    digitalWrite(pc_pins.cs, HIGH);
    SPI.endTransaction();
}

// 1Mbpsとこのボード宛て4IDだけを通すフィルタでMCP2515を設定する
static int setup_mcp2515(int esp32_id)
{
    if (mcp2515->reset() != MCP2515::ERROR_OK) {
        return 1;
    }
    if (mcp2515->setBitrate(CAN_1000KBPS, MCP_16MHZ) != MCP2515::ERROR_OK) {
        return 2;
    }
    mcp2515->setConfigMode();
    mcp2515->setFilterMask(MCP2515::MASK0, false, PC_CAN_ID_MASK);
    mcp2515->setFilterMask(MCP2515::MASK1, false, PC_CAN_ID_MASK);
    mcp2515->setFilter(MCP2515::RXF0, false, esp32_id);
    mcp2515->setFilter(MCP2515::RXF1, false, esp32_id);
    mcp2515->setFilter(MCP2515::RXF2, false, esp32_id);
    mcp2515->setFilter(MCP2515::RXF3, false, esp32_id);
    mcp2515->setFilter(MCP2515::RXF4, false, esp32_id);
    mcp2515->setFilter(MCP2515::RXF5, false, esp32_id);
    enable_rx_interrupts_only();
    if (mcp2515->setNormalMode() != MCP2515::ERROR_OK) {
        return 3;
    }
    return 0;
}

// PC側のCAN(MCP2515)を初期化し、受信タスクと割り込みを起動する
int init_can(int esp32_id, const struct mcp2515_pins *pins, struct dji_motor **motors)
{
    struct can_frame dummy;

    if (mcp2515 != NULL) {
        return 4;
    }
    pc_pins = *pins;
    pc_motors = motors;

    pinMode(pc_pins.reset, OUTPUT);
    digitalWrite(pc_pins.reset, HIGH);
    delay(10);

    SPI.begin(pc_pins.sck, pc_pins.miso, pc_pins.mosi, pc_pins.cs);
    mcp2515 = new MCP2515(pc_pins.cs, PC_CAN_SPI_CLOCK, &SPI);

    int err = setup_mcp2515(esp32_id);
    if (err != 0) {
        return err;
    }
    while (mcp2515->readMessage(&dummy) == MCP2515::ERROR_OK) {
    }

    pinMode(pc_pins.int_pin, INPUT_PULLUP);
    xTaskCreate(can_receive_task, "pc_can", PC_CAN_TASK_STACK, NULL, PC_CAN_TASK_PRIORITY, &pc_task);
    attachInterrupt(digitalPinToInterrupt(pc_pins.int_pin), mcp2515_isr, FALLING);
    return 0;
}
