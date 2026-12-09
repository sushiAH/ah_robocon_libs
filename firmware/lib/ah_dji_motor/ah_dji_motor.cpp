#include <math.h>

#include <ah_dji_motor.h>
#include <ah_pid_controller.h>
#include <operating_mode.h>

#define DJI_NO_MODE 255

// 上下限 ±limit でクリップする
static float clamp_value(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

// PIDのゲインと上限を設定し、内部状態を0にする
static void init_pid(float kp, float ki, float kd, float i_limit, float out_limit, struct dji_pid *p)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->i_limit = i_limit;
    p->out_limit = out_limit;
    p->integral = 0.0f;
    p->pre_error = 0.0f;
}

// PIDの積分と前回偏差を0にする
static void reset_pid(struct dji_pid *p)
{
    p->integral = 0.0f;
    p->pre_error = 0.0f;
}

// 位置型PIDを1周期計算する(積分と出力を上限でクリップ)
static float run_pid(float error, float dt, struct dji_pid *p)
{
    p->integral = clamp_value(p->integral + p->ki * error * dt, p->i_limit);
    float derivative = p->kd * (error - p->pre_error) / dt;
    p->pre_error = error;
    return clamp_value(p->kp * error + p->integral + derivative, p->out_limit);
}

// 回転方向の設定から、出力軸の正の向きの符号を返す
static float dir_sign(struct dji_motor *m)
{
    if (m->rot_dir == 1) {
        return -1.0f;
    }
    return 1.0f;
}

// モーターの種類ごとの減速比・電流上限と、既定のゲインで初期化する
void dji_init_motor(int esc_id, int type, struct dji_motor *m)
{
    m->esc_id = esc_id;
    m->type = type;
    m->gear_ratio = DJI_M3508_GEAR_RATIO;
    m->max_current = DJI_M3508_MAX_CURRENT;
    if (type == DJI_M2006) {
        m->gear_ratio = DJI_M2006_GEAR_RATIO;
        m->max_current = DJI_M2006_MAX_CURRENT;
    }
    m->fb.angle = 0;
    m->fb.rpm = 0;
    m->fb.current = 0;
    m->fb.temperature = 0;
    m->fb.count = 0;
    m->fb.last_angle = 0;
    m->fb.last_update_ms = 0;
    m->fb.received = 0;
    m->mode = stop_mode;
    m->pre_mode = DJI_NO_MODE;
    m->rot_dir = 0;
    m->online = 0;
    m->goal_pos = 0.0f;
    m->goal_vel = 0.0f;
    m->goal_current = 0;
    m->origin_count = 0;
    m->limit_min = 0.0f;
    m->limit_max = 0.0f;
    init_pid(10.0f, 0.0f, 0.0f, 360.0f, 1800.0f, &m->pos_pid);
    init_pid(8.0f, 300.0f, 0.0f, (float)m->max_current, (float)m->max_current, &m->vel_pid);
    m->max_vel = 0.0f;
    m->max_acc = 0.0f;
    m->smooth_target = 0.0f;
    m->v_state = 0.0f;
    m->output_current = 0;
}

// フィードバック(角度・回転数・電流・温度)を取り出し、多回転のカウントを更新する
void dji_parse_feedback(const uint8_t *data, uint32_t now_ms, struct dji_feedback *fb)
{
    fb->angle = (uint16_t)((data[0] << 8) | data[1]);
    fb->rpm = (int16_t)((data[2] << 8) | data[3]);
    fb->current = (int16_t)((data[4] << 8) | data[5]);
    fb->temperature = data[6];
    fb->last_update_ms = now_ms;
    if (!fb->received) {
        fb->received = 1;
        fb->last_angle = fb->angle;
        fb->count = 0;
        return;
    }
    int delta = (int)fb->angle - (int)fb->last_angle;
    if (delta > DJI_COUNTS_PER_REV / 2) {
        delta -= DJI_COUNTS_PER_REV;
    } else if (delta < -DJI_COUNTS_PER_REV / 2) {
        delta += DJI_COUNTS_PER_REV;
    }
    fb->count += delta;
    fb->last_angle = fb->angle;
}

// ESCのID(1〜8)からフィードバックのCAN IDを返す
int dji_feedback_id(int esc_id)
{
    return DJI_FEEDBACK_BASE_ID + esc_id;
}

// 出力軸の角度[deg]を、停止モードを抜けた位置を0として計算する
float dji_calc_pos_deg(struct dji_motor *m)
{
    float rotor_rev = (float)(m->fb.count - m->origin_count) / DJI_COUNTS_PER_REV;
    return dir_sign(m) * rotor_rev * 360.0f / m->gear_ratio;
}

// 出力軸の回転速度[rps]を計算する
float dji_calc_vel_rps(struct dji_motor *m)
{
    return dir_sign(m) * m->fb.rpm / (60.0f * m->gear_ratio);
}

// 停止:電流0、原点を今の位置にし、目標値とPIDをリセットして、範囲制限を解除する
static int16_t run_stop(struct dji_motor *m)
{
    m->origin_count = m->fb.count;
    m->limit_min = 0.0f;
    m->limit_max = 0.0f;
    m->goal_pos = 0.0f;
    m->goal_vel = 0.0f;
    m->goal_current = 0;
    reset_pid(&m->pos_pid);
    reset_pid(&m->vel_pid);
    return 0;
}

// 速度制御:出力軸の目標速度[rps]とのずれをローターrpmにしてPIDで電流を決める
static int16_t run_velocity(struct dji_motor *m, float target_rps, float dt)
{
    float error_rpm = (target_rps - dji_calc_vel_rps(m)) * 60.0f * m->gear_ratio;
    float current = run_pid(error_rpm, dt, &m->vel_pid);
    current = clamp_value(current, (float)m->max_current);
    return (int16_t)(dir_sign(m) * current);
}

// 範囲制限が有効か(最大値が最小値より大きいか)を返す
static int limit_enabled(struct dji_motor *m)
{
    return m->limit_max > m->limit_min;
}

// 範囲制限が有効なら、範囲の外へ向かう電流を0にする(判定は回転方向をそろえた向きで行う)
static int16_t limit_current(struct dji_motor *m, int16_t current)
{
    if (!limit_enabled(m)) {
        return current;
    }
    int logical = (int)(dir_sign(m) * current);
    logical = limit_output_by_range(logical, dji_calc_pos_deg(m), m->limit_min, m->limit_max);
    return (int16_t)(dir_sign(m) * logical);
}

// 位置制御:台形プロファイルの速度を前送りし、位置PIDの補正を足して速度制御に渡す
static int16_t run_position(struct dji_motor *m, float dt)
{
    float goal = m->goal_pos;
    if (limit_enabled(m)) {
        goal = clamp_goal_to_range(goal, m->limit_min, m->limit_max);
    }
    m->smooth_target = calc_profile_vel(goal, m->smooth_target, &m->v_state, m->max_vel, m->max_acc, dt);
    float correction = run_pid(m->smooth_target - dji_calc_pos_deg(m), dt, &m->pos_pid);
    float target_rps = (m->v_state + correction) / 360.0f;
    return run_velocity(m, target_rps, dt);
}

// 電流直接指令:目標電流を上限でクリップしてそのまま出す
static int16_t run_direct_current(struct dji_motor *m)
{
    float current = clamp_value((float)m->goal_current, (float)m->max_current);
    return (int16_t)(dir_sign(m) * current);
}

// モードが変わった直後に、PIDとプロファイルを今の位置からやり直す
static void start_mode(struct dji_motor *m)
{
    reset_pid(&m->pos_pid);
    reset_pid(&m->vel_pid);
    m->smooth_target = dji_calc_pos_deg(m);
    m->v_state = 0.0f;
}

// オンライン判定のあと、モードに応じて1周期分の出力電流を計算する
int16_t dji_update_control(struct dji_motor *m, uint32_t now_ms, float dt)
{
    m->online = m->fb.received && (now_ms - m->fb.last_update_ms < DJI_OFFLINE_MS);
    if (!m->online) {
        reset_pid(&m->pos_pid);
        reset_pid(&m->vel_pid);
        m->pre_mode = DJI_NO_MODE;
        m->output_current = 0;
        return 0;
    }
    if (m->mode != m->pre_mode) {
        start_mode(m);
        m->pre_mode = m->mode;
    }
    int16_t current = 0;
    if (m->mode == encoder_position_mode) {
        current = run_position(m, dt);
    } else if (m->mode == velocity_mode) {
        current = run_velocity(m, m->goal_vel, dt);
    } else if (m->mode == pwm_mode) {
        current = run_direct_current(m);
    } else {
        current = run_stop(m);
    }
    current = limit_current(m, current);
    m->output_current = current;
    return current;
}

// 4台分の電流指令を、上位バイトが先の8バイトに詰める
void dji_pack_currents(const int16_t *currents, uint8_t *data)
{
    for (int i = 0; i < 4; i++) {
        data[i * 2] = (uint8_t)((currents[i] >> 8) & 0xFF);
        data[i * 2 + 1] = (uint8_t)(currents[i] & 0xFF);
    }
}

// ロックを取って動作モードを書き込む
void dji_set_mode(uint8_t mode, struct dji_motor *m)
{
    dji_lock();
    m->mode = mode;
    dji_unlock();
}

// ロックを取って目標位置[deg]を書き込む
void dji_set_pos(float goal_pos, struct dji_motor *m)
{
    dji_lock();
    m->goal_pos = goal_pos;
    dji_unlock();
}

// ロックを取って目標速度[rps]を書き込む
void dji_set_vel(float goal_vel, struct dji_motor *m)
{
    dji_lock();
    m->goal_vel = goal_vel;
    dji_unlock();
}

// ロックを取って目標電流(ESCの生の値)を書き込む
void dji_set_current(int32_t goal_current, struct dji_motor *m)
{
    dji_lock();
    m->goal_current = goal_current;
    dji_unlock();
}

// ロックを取って位置PIDのPゲインを書き込む
void dji_set_pos_p_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->pos_pid.kp = gain;
    dji_unlock();
}

// ロックを取って位置PIDのIゲインを書き込む
void dji_set_pos_i_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->pos_pid.ki = gain;
    dji_unlock();
}

// ロックを取って位置PIDのDゲインを書き込む
void dji_set_pos_d_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->pos_pid.kd = gain;
    dji_unlock();
}

// ロックを取って速度PIDのPゲインを書き込む
void dji_set_vel_p_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->vel_pid.kp = gain;
    dji_unlock();
}

// ロックを取って速度PIDのIゲインを書き込む
void dji_set_vel_i_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->vel_pid.ki = gain;
    dji_unlock();
}

// ロックを取って速度PIDのDゲインを書き込む
void dji_set_vel_d_gain(float gain, struct dji_motor *m)
{
    dji_lock();
    m->vel_pid.kd = gain;
    dji_unlock();
}

// ロックを取って回転方向を書き込み、向きが変わったら制御をやり直す
void dji_set_rot_dir(uint8_t rot_dir, struct dji_motor *m)
{
    dji_lock();
    if (m->rot_dir != rot_dir) {
        m->rot_dir = rot_dir;
        m->pre_mode = DJI_NO_MODE;
    }
    dji_unlock();
}

// ロックを取ってプロファイルの最大速度[deg/s]を書き込む
void dji_set_profile_vel(float max_vel, struct dji_motor *m)
{
    dji_lock();
    m->max_vel = max_vel;
    dji_unlock();
}

// ロックを取ってプロファイルの最大加速度[deg/s^2]を書き込む
void dji_set_profile_accel(float max_acc, struct dji_motor *m)
{
    dji_lock();
    m->max_acc = max_acc;
    dji_unlock();
}

// ロックを取って範囲制限の最小角度[deg]を書き込む(停止で原点が変わるため、停止すると解除される)
void dji_set_limit_min(float angle, struct dji_motor *m)
{
    dji_lock();
    m->limit_min = angle;
    dji_unlock();
}

// ロックを取って範囲制限の最大角度[deg]を書き込む(停止で原点が変わるため、停止すると解除される)
void dji_set_limit_max(float angle, struct dji_motor *m)
{
    dji_lock();
    m->limit_max = angle;
    dji_unlock();
}

// ロックを取って出力軸の現在角度[deg]を読み出す
float dji_get_current_pos(struct dji_motor *m)
{
    dji_lock();
    float pos = dji_calc_pos_deg(m);
    dji_unlock();
    return pos;
}

// ロックを取って出力軸の現在速度[rps]を読み出す
float dji_get_current_vel(struct dji_motor *m)
{
    dji_lock();
    float vel = dji_calc_vel_rps(m);
    dji_unlock();
    return vel;
}
