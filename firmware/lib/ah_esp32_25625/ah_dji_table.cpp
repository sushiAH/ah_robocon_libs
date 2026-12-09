#include <stddef.h>

#include <ah_dji_table.h>

// データ長に応じて data[1] 以降を書き込み値に組み立てる(DCモーター版と同じ)
int dji_read_target(const uint8_t *data, int dlc, int32_t *target)
{
    if (dlc == 2) {
        *target = data[1];
        return 0;
    }
    if (dlc == 3) {
        *target = data[2] << 8 | data[1];
        return 0;
    }
    if (dlc == 4) {
        *target = data[3] << 16 | data[2] << 8 | data[1];
        return 0;
    }
    if (dlc == 5) {
        *target = (int32_t)((uint32_t)data[4] << 24 | (uint32_t)data[3] << 16 | (uint32_t)data[2] << 8 | data[1]);
        return 0;
    }
    return 1;
}

// アドレスに応じて、1000で割った値をDJIモーターの指令・設定に書き込む
int dji_write_to_control_table(struct dji_motor *m, uint8_t table_addr, int32_t data)
{
    float value = data / 1000.0f;
    if (table_addr == OPERATING_MODE_ADDR) {
        dji_set_mode((uint8_t)data, m);
    } else if (table_addr == GOAL_POS_ADDR) {
        dji_set_pos(value, m);
    } else if (table_addr == GOAL_VEL_ADDR) {
        dji_set_vel(value, m);
    } else if (table_addr == GOAL_PWM_ADDR) {
        dji_set_current((int32_t)value, m);
    } else if (table_addr == POS_P_ADDR) {
        dji_set_pos_p_gain(value, m);
    } else if (table_addr == POS_I_ADDR) {
        dji_set_pos_i_gain(value, m);
    } else if (table_addr == POS_D_ADDR) {
        dji_set_pos_d_gain(value, m);
    } else if (table_addr == VEL_P_ADDR) {
        dji_set_vel_p_gain(value, m);
    } else if (table_addr == VEL_I_ADDR) {
        dji_set_vel_i_gain(value, m);
    } else if (table_addr == VEL_D_ADDR) {
        dji_set_vel_d_gain(value, m);
    } else if (table_addr == MOTOR_ROT_DIR_ADDR) {
        dji_set_rot_dir((uint8_t)data, m);
    } else if (table_addr == MAX_PROFILE_VEL) {
        dji_set_profile_vel(value, m);
    } else if (table_addr == MAX_PROFILE_ACCEL) {
        dji_set_profile_accel(value, m);
    } else if (table_addr == ENC_LIMIT_MIN_ADDR) {
        dji_set_limit_min(value, m);
    } else if (table_addr == ENC_LIMIT_MAX_ADDR) {
        dji_set_limit_max(value, m);
    } else {
        return table_addr;
    }
    return 0;
}

// アドレスに応じて、出力軸の角度[deg]・速度[rps]を1000倍した整数で返す
int32_t dji_read_current_data(struct dji_motor *m, uint8_t table_addr)
{
    if (table_addr == CURRENT_POS_ADDR) {
        return (int32_t)(dji_get_current_pos(m) * 1000.0f);
    }
    if (table_addr == CURRENT_SPEED_ADDR) {
        return (int32_t)(dji_get_current_vel(m) * 1000.0f);
    }
    return 0;
}

// PCからの1フレームを処理し、読み出し要求なら返信IDと値を設定して1を返す
int dji_handle_pc_frame(uint32_t can_id, const uint8_t *data, int dlc, struct dji_motor **motors,
                        uint32_t *reply_id, int32_t *reply_value)
{
    int motor_id = can_id & 0x00F;
    if (dlc < 1 || motor_id >= DJI_PC_MOTOR_COUNT || motors[motor_id] == NULL) {
        return 0;
    }
    uint8_t table_addr = data[0];
    if (table_addr == CURRENT_POS_ADDR || table_addr == CURRENT_SPEED_ADDR) {
        *reply_id = can_id + 4;
        *reply_value = dji_read_current_data(motors[motor_id], table_addr);
        return 1;
    }
    int32_t target = 0;
    if (dji_read_target(data, dlc, &target) != 0) {
        return 0;
    }
    dji_write_to_control_table(motors[motor_id], table_addr, target);
    return 0;
}
