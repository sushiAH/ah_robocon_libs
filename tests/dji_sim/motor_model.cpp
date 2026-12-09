#include <math.h>
#include "motor_model.h"

// M3508(C620)のおおよその物理定数で初期化する
void model_init_m3508(struct motor_model *m)
{
    m->gear = 3591.0f / 187.0f;
    m->kt_rotor = 0.3f / m->gear;
    m->amp_per_raw = 20.0f / 16384.0f;
    m->max_raw = 16384.0f;
    m->j_rotor = 1.5e-5f;
    m->j_load_out = 0.002f;
    m->b_rotor = 2e-6f;
    m->omega_max = 482.0f / 60.0f * 2.0f * M_PI * m->gear;
    m->tau_current = 0.0005f;
    m->current_a = 0.0f;
    m->theta = 0.3f;
    m->omega = 0.0f;
    m->load_torque_out = 0.0f;
}

// M2006(C610)のおおよその物理定数で初期化する
void model_init_m2006(struct motor_model *m)
{
    m->gear = 36.0f;
    m->kt_rotor = 0.18f / m->gear;
    m->amp_per_raw = 10.0f / 10000.0f;
    m->max_raw = 10000.0f;
    m->j_rotor = 5e-6f;
    m->j_load_out = 0.001f;
    m->b_rotor = 1e-6f;
    m->omega_max = 500.0f / 60.0f * 2.0f * M_PI * m->gear;
    m->tau_current = 0.0005f;
    m->current_a = 0.0f;
    m->theta = 1.0f;
    m->omega = 0.0f;
    m->load_torque_out = 0.0f;
}

// 電流指令から電流応答・トルク・回転を微小時間だけ進める
void model_step(struct motor_model *m, int16_t command_raw, float dt)
{
    float cmd = command_raw;
    if (cmd > m->max_raw) {
        cmd = m->max_raw;
    }
    if (cmd < -m->max_raw) {
        cmd = -m->max_raw;
    }
    float target_a = cmd * m->amp_per_raw;
    float i_max = m->max_raw * m->amp_per_raw;
    float avail = i_max * (1.0f - fabsf(m->omega) / m->omega_max);
    if (avail < 0.0f) {
        avail = 0.0f;
    }
    if (target_a * m->omega > 0.0f && fabsf(target_a) > avail) {
        target_a = copysignf(avail, target_a);
    }
    m->current_a += (target_a - m->current_a) * dt / m->tau_current;
    float j = m->j_rotor + m->j_load_out / (m->gear * m->gear);
    float torque = m->kt_rotor * m->current_a - m->b_rotor * m->omega - m->load_torque_out / m->gear;
    m->omega += torque / j * dt;
    m->theta += m->omega * dt;
}

// 実機と同じ形式(角度・rpm・電流・温度)のフィードバック8バイトを作る
void model_feedback(struct motor_model *m, uint8_t *data)
{
    float rev = m->theta / (2.0f * M_PI);
    float frac = rev - floorf(rev);
    uint16_t angle = (uint16_t)(frac * 8192.0f) & 0x1FFF;
    int16_t rpm = (int16_t)lrintf(m->omega / (2.0f * M_PI) * 60.0f);
    int16_t cur = (int16_t)lrintf(m->current_a / m->amp_per_raw);
    data[0] = angle >> 8;
    data[1] = angle & 0xFF;
    data[2] = (uint16_t)rpm >> 8;
    data[3] = rpm & 0xFF;
    data[4] = (uint16_t)cur >> 8;
    data[5] = cur & 0xFF;
    data[6] = 30;
    data[7] = 0;
}
