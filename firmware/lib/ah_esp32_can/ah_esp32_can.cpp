#include <ESP32-TWAI-CAN.hpp>
#include <ah_esp32_can.h>

// int32の値をリトルエンディアン4バイトにしてCANフレームで送信する
static void send_frame(int tx_frame_id, int32_t send_data_integer)
{
    uint8_t split_data[4] = {0};
    CanFrame txFrame;

    from_int32_to_bytes(send_data_integer, split_data);
    txFrame.identifier = tx_frame_id;
    txFrame.extd = 0;
    txFrame.data_length_code = 4;
    txFrame.data[0] = split_data[0];
    txFrame.data[1] = split_data[1];
    txFrame.data[2] = split_data[2];
    txFrame.data[3] = split_data[3];
    ESP32Can.writeFrame(txFrame);
}

// 受信フレームのデータ長に応じて data[1] 以降を書き込み値に組み立てる
static int read_target_from_frame(CanFrame *rxFrame, int32_t *target)
{
    int frame_length = rxFrame->data_length_code;

    if (frame_length < 2) {
        return 1;
    } else if (frame_length == 2) {
        *target = rxFrame->data[1];
        return 0;
    } else if (frame_length == 3) {
        *target = rxFrame->data[2] << 8 | rxFrame->data[1];
        return 0;
    } else if (frame_length == 4) {
        *target = rxFrame->data[3] << 16 | rxFrame->data[2] << 8 | rxFrame->data[1];
        return 0;
    } else if (frame_length == 5) {
        *target = rxFrame->data[4] << 24 | rxFrame->data[3] << 16 | rxFrame->data[2] << 8 | rxFrame->data[1];
        return 0;
    }
    return 1;
}

// テーブルアドレスに対応する共有変数へ値を1000で割って書き込む
static int write_to_control_table(motor_controller *ctrl, uint8_t table_addr, int32_t data)
{
    if (table_addr == OPERATING_MODE_ADDR) {
        set_mode(uint8_t(data), ctrl);
        return 0;
    } else if (table_addr == GOAL_POS_ADDR) {
        set_pos(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == GOAL_VEL_ADDR) {
        set_vel(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == POS_P_ADDR) {
        set_pos_p_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == POS_I_ADDR) {
        set_pos_i_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == POS_D_ADDR) {
        set_pos_d_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == VEL_P_ADDR) {
        set_vel_p_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == VEL_I_ADDR) {
        set_vel_i_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == VEL_D_ADDR) {
        set_vel_d_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == GOAL_PWM_ADDR) {
        set_pwm(int(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == AIR_ADDR) {
        set_air(uint8_t(data), ctrl);
        return 0;
    } else if (table_addr == MOTOR_ROT_DIR_ADDR) {
        set_motor_rot_dir(uint8_t(data), ctrl);
        return 0;
    } else if (table_addr == MAX_PROFILE_VEL) {
        set_profile_vel(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == MAX_PROFILE_ACCEL) {
        set_profile_accel(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == FF_VEL_GAIN_ADDR) {
        set_ff_vel_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == FF_ACC_GAIN_ADDR) {
        set_ff_acc_gain(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == POT_LIMIT_MIN_ADDR) {
        set_pot_limit_min(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == POT_LIMIT_MAX_ADDR) {
        set_pot_limit_max(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == ENC_LIMIT_MIN_ADDR) {
        set_enc_limit_min(float(data / 1000.00), ctrl);
        return 0;
    } else if (table_addr == ENC_LIMIT_MAX_ADDR) {
        set_enc_limit_max(float(data / 1000.00), ctrl);
        return 0;

    } else {
        return table_addr;
    }
}

// テーブルアドレスに対応する現在値を1000倍した整数で返す
static int32_t read_current_data(motor_controller *ctrl, uint8_t table_addr, uint8_t motor_id)
{
    int32_t current_data = 0;
    if (table_addr == CURRENT_POS_ADDR) {
        current_data = int32_t(get_current_pos(ctrl) * 1000);
        return current_data;
    } else if (table_addr == CURRENT_SPEED_ADDR) {
        current_data = int32_t(get_current_vel(ctrl) * 1000);
        return current_data;
    } else if (table_addr == CURRENT_POT_ADDR) {
        current_data = int32_t(get_current_pot(ctrl) * 1000);
        return current_data;
    }
    return 0;
}

// CANフレームを待ち受け、書き込みと現在値の返信を繰り返すFreeRTOSタスク
static void can_receive_task(void *pvParameters)
{
    uint8_t table_addr = 0;
    uint8_t rx_motor_id = 0;
    int32_t target = 0;
    int32_t current_data = 0;
    motor_controller *ctrl = (motor_controller *)pvParameters;
    CanFrame rxFrame;

    while (1) {
        if (ESP32Can.readFrame(&rxFrame, portMAX_DELAY)) {
            read_target_from_frame(&rxFrame, &target);
            rx_motor_id = rxFrame.identifier & 0x00F;
            table_addr = rxFrame.data[0];
            write_to_control_table(&ctrl[rx_motor_id], table_addr, target);
            current_data = read_current_data(&ctrl[rx_motor_id], table_addr, rx_motor_id);
            if (table_addr == CURRENT_SPEED_ADDR || table_addr == CURRENT_POS_ADDR || table_addr == CURRENT_POT_ADDR) {
                int tx_frame_id = rxFrame.identifier + 4;
                send_frame(tx_frame_id, current_data);
            }
        }
    }
}

// ハードウェアフィルタ付きでTWAIを1Mbpsで開始し、受信タスクを起動する
void init_can(int esp32_id, motor_controller *ctrl)
{
    unsigned long acceptance_code = (esp32_id << 21);
    unsigned long acceptance_mask = (0x003 << 21) | 0x1FFFFF;

    twai_filter_config_t f_config = {
        .acceptance_code = acceptance_code, .acceptance_mask = acceptance_mask, .single_filter = true};

    ESP32Can.begin(TWAI_SPEED_1000KBPS, 5, 4, 100, 100, &f_config, nullptr, nullptr);

    xTaskCreate(can_receive_task,
                "can",
                4096,
                (void *)ctrl,
                2,
                NULL);
}
