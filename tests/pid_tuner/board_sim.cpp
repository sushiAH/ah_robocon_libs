#include <math.h>
#include <stdint.h>
#include <string.h>

#include "../dji_sim/motor_model.h"
#include <ah_control_table.h>
#include <ah_dji_motor.h>
#include <ah_dji_table.h>
#include <ah_motor_output.h>
#include <ah_pid_controller.h>
#include <operating_mode.h>

#define MOTOR_COUNT 4
#define DC_PERIOD_MS 10
#define DC_MAX_PWM 1000
#define DC_MAX_I 1000
#define DC_ENC_RES 2048
#define DC_VBAT 12.0f
#define DC_R 2.0f
#define DC_KE 0.382f
#define DC_J 0.002f
#define DC_B 0.0005f
#define DC_FRICTION 0.05f
#define SUBSTEPS 10
#define POT_GEAR 3.0f
#define POT_STOP_LOW 200.0f
#define POT_STOP_HIGH 2800.0f
#define POT_FULL_SCALE 3600.0f
#define BOARD_ID_MASK 0x7FC
#define MECH_TOLERANCE 0.5f

struct dc_board {
    float theta;
    float omega;
    int pwm;
    int64_t count;
    int64_t pre_count;
    uint8_t mode;
    float goal_pos;
    float goal_vel;
    int goal_pwm;
    float enc_vel;
    float enc_pos;
    struct pos_pid_controller pos_pid;
    struct vel_pid_controller vel_pid;
    struct feedforward ff;
    uint8_t pos_started;
    uint8_t rot_dir;
    int has_pot;
    float pot_offset;
    float pot_sign;
    int pot_broken;
    float pot_min_seen;
    float pot_max_seen;
    float pot_limit_min;
    float pot_limit_max;
    float pot_angle;
    float enc_limit_min;
    float enc_limit_max;
    uint8_t goal_pos_set;
    int driver;
    float polarity;
};

static int board_type = 0;
static uint32_t board_id = 0x010;
static struct dc_board dcs[MOTOR_COUNT];
static struct motor_model dji_models[MOTOR_COUNT];
static struct dji_motor djis[MOTOR_COUNT];
static struct dji_motor *dji_motors[MOTOR_COUNT];
static uint32_t now_ms = 1000;
static float dc_vbat = DC_VBAT;

struct mech_range {
    int enabled;
    float origin;
    float low;
    float high;
    float min_seen;
    float max_seen;
    int broken;
};
static struct mech_range mechs[MOTOR_COUNT];

void dji_lock() {}
void dji_unlock() {}

// ポテンショの軸の本当の角度[deg]を返す(エンコーダーの軸から POT_GEAR で減速)
static float pot_true_angle(struct dc_board *d)
{
    return d->pot_offset + d->pot_sign * d->theta * 180.0f / (float)M_PI / POT_GEAR;
}

// ADC(12bit、3600°)と同じ分解能でポテンショの読みを返す
static float read_pot_sim(struct dc_board *d)
{
    float angle = pot_true_angle(d);
    if (angle < 0.0f) {
        angle = 0.0f;
    }
    if (angle > POT_FULL_SCALE - 1.0f) {
        angle = POT_FULL_SCALE - 1.0f;
    }
    int raw = (int)(angle * 4096.0f / POT_FULL_SCALE);
    return raw * POT_FULL_SCALE / 4096.0f;
}

// ポテンショの動いた範囲を記録し、機械的な端を超えたら壊れたことを記録して止める
static void check_pot_stop(struct dc_board *d)
{
    float angle = pot_true_angle(d);
    if (angle < d->pot_min_seen) {
        d->pot_min_seen = angle;
    }
    if (angle > d->pot_max_seen) {
        d->pot_max_seen = angle;
    }
    if (!d->has_pot || (angle > POT_STOP_LOW && angle < POT_STOP_HIGH)) {
        return;
    }
    d->pot_broken = 1;
    d->omega = 0.0f;
}

// ファームウェアと同じ calc_motor_output で2本のピンの値を求め、モーターにかかる符号付きのデューティに直す
static int driver_duty(struct dc_board *d)
{
    struct motor_output out = calc_motor_output(d->driver, d->pwm, d->rot_dir);
    if (d->driver == DRIVER_IBT2) {
        return out.duty_a - out.duty_b;
    }
    if (out.duty_b) {
        return -out.duty_a;
    }
    return out.duty_a;
}

// DCモーターを電圧・逆起電力・粘性摩擦・クーロン摩擦のモデルで微小時間だけ進める
static void dc_motor_step(struct dc_board *d, float dt)
{
    float volt = d->polarity * dc_vbat * driver_duty(d) / (float)DC_MAX_PWM;
    float current = (volt - DC_KE * d->omega) / DC_R;
    float torque = DC_KE * current - DC_B * d->omega;
    if (fabsf(d->omega) > 1e-3f) {
        torque -= copysignf(DC_FRICTION, d->omega);
    } else if (fabsf(torque) < DC_FRICTION) {
        torque = 0.0f;
        d->omega = 0.0f;
    } else {
        torque -= copysignf(DC_FRICTION, torque);
    }
    d->omega += torque / DC_J * dt;
    d->theta += d->omega * dt;
    d->count = (int64_t)floorf(d->theta / (2.0f * (float)M_PI) * DC_ENC_RES);
    check_pot_stop(d);
}

// ファームウェアの update_enc と同じく、10 ms のカウント差から速度と角度を更新する
static void dc_update_enc(struct dc_board *d, float dt)
{
    int64_t diff = d->count - d->pre_count;
    d->enc_vel = diff / dt / (float)DC_ENC_RES;
    d->enc_pos += diff * 360.0f / DC_ENC_RES;
    d->pre_count = d->count;
}

// ファームウェアの calc_mode_output と同じく、動作モードに応じたPWMを計算する
static int dc_mode_output(struct dc_board *d, float dt)
{
    if (d->mode == potentio_position_mode) {
        d->goal_pos = hold_goal_until_set(d->goal_pos, d->pot_angle, &d->goal_pos_set);
        float goal = d->goal_pos;
        if (d->pot_limit_max > d->pot_limit_min) {
            goal = clamp_goal_to_range(goal, d->pot_limit_min, d->pot_limit_max);
        }
        d->enc_pos = d->pot_angle;
        if (!d->pos_started) {
            d->pos_pid.current_smooth_target = d->pot_angle;
            d->pos_started = 1;
        }
        return calc_pos_control(goal, d->pot_angle, dt, &d->pos_pid, &d->ff);
    }
    dc_update_enc(d, dt);
    if (d->mode == encoder_position_mode) {
        if (!d->pos_started) {
            d->pos_pid.current_smooth_target = d->enc_pos;
            d->pos_started = 1;
        }
        float goal = d->goal_pos;
        if (d->enc_limit_max > d->enc_limit_min) {
            goal = clamp_goal_to_range(goal, d->enc_limit_min, d->enc_limit_max);
        }
        return calc_pos_control(goal, d->enc_pos, dt, &d->pos_pid, &d->ff);
    }
    if (d->mode == velocity_mode) {
        return calc_vel_control(d->goal_vel, d->enc_vel, dt, &d->vel_pid, &d->ff);
    }
    return d->goal_pwm;
}

// 停止モード:出力0、エンコーダー・PID・前送りの状態と目標値を0に戻し、エンコーダーの範囲制限を解除する
static void dc_stop(struct dc_board *d)
{
    d->pwm = 0;
    d->enc_limit_min = 0.0f;
    d->enc_limit_max = 0.0f;
    d->enc_pos = 0.0f;
    d->enc_vel = 0.0f;
    d->pre_count = d->count;
    d->pos_started = 0;
    reset_pos_pid(&d->pos_pid);
    reset_vel_pid(&d->vel_pid);
    reset_feedforward(&d->ff);
    d->goal_pos = 0.0f;
    d->goal_vel = 0.0f;
    d->goal_pos_set = 0;
}

// ファームウェアの run_pid_by_operating と同じ処理(前送り、ポテンショの範囲制限を含む)を1周期実行する
static void dc_control(struct dc_board *d, float dt)
{
    if (d->pot_limit_max > d->pot_limit_min || d->mode == potentio_position_mode) {
        d->pot_angle = read_pot_sim(d);
    }
    if (d->mode == stop_mode) {
        dc_stop(d);
        return;
    }
    int pwm = dc_mode_output(d, dt);
    if (d->pot_limit_max > d->pot_limit_min) {
        pwm = limit_output_by_range(pwm, d->pot_angle, d->pot_limit_min, d->pot_limit_max);
    }
    if (d->enc_limit_max > d->enc_limit_min) {
        pwm = limit_output_by_range(pwm, d->enc_pos, d->enc_limit_min, d->enc_limit_max);
    }
    d->pwm = pwm;
}

// ファームウェアの write_to_control_table と同じ対応で、PIDのゲインと前送り・範囲制限を書き込む
static int dc_write_config(struct dc_board *d, uint8_t addr, float x)
{
    if (addr == POS_P_ADDR) {
        d->pos_pid.kp = x;
    } else if (addr == POS_I_ADDR) {
        d->pos_pid.ki = x;
    } else if (addr == POS_D_ADDR) {
        d->pos_pid.kd = x;
    } else if (addr == VEL_P_ADDR) {
        d->vel_pid.kp = x;
    } else if (addr == VEL_I_ADDR) {
        d->vel_pid.ki = x;
    } else if (addr == VEL_D_ADDR) {
        d->vel_pid.kd = x;
    } else if (addr == MAX_PROFILE_VEL) {
        d->pos_pid.max_vel = x;
    } else if (addr == MAX_PROFILE_ACCEL) {
        d->pos_pid.max_acc = x;
    } else if (addr == FF_VEL_GAIN_ADDR) {
        d->ff.vel_gain = x;
    } else if (addr == FF_ACC_GAIN_ADDR) {
        d->ff.acc_gain = x;
    } else if (addr == POT_LIMIT_MIN_ADDR) {
        d->pot_limit_min = x;
    } else if (addr == POT_LIMIT_MAX_ADDR) {
        d->pot_limit_max = x;
    } else if (addr == ENC_LIMIT_MIN_ADDR) {
        d->enc_limit_min = x;
    } else if (addr == ENC_LIMIT_MAX_ADDR) {
        d->enc_limit_max = x;
    } else {
        return 1;
    }
    return 0;
}

// ファームウェアの write_to_control_table と同じ対応で、DC版の値を書き込む
static void dc_write(struct dc_board *d, uint8_t addr, int32_t data)
{
    float x = data / 1000.0f;
    if (addr == OPERATING_MODE_ADDR) {
        d->mode = (uint8_t)data;
    } else if (addr == GOAL_POS_ADDR) {
        d->goal_pos = x;
        d->goal_pos_set = 1;
    } else if (addr == GOAL_VEL_ADDR) {
        d->goal_vel = x;
    } else if (addr == GOAL_PWM_ADDR) {
        d->goal_pwm = (int)x;
    } else if (addr == MOTOR_ROT_DIR_ADDR) {
        d->rot_dir = (uint8_t)data;
    } else {
        dc_write_config(d, addr, x);
    }
}

// DC版の読み出し要求に返す値を求める(アドレス4:角度、5:速度、20:ポテンショ)
static int32_t dc_read(struct dc_board *d, uint8_t addr)
{
    if (addr == CURRENT_POS_ADDR) {
        return (int32_t)(d->enc_pos * 1000.0f);
    }
    if (addr == CURRENT_POT_ADDR) {
        return (int32_t)(d->pot_angle * 1000.0f);
    }
    return (int32_t)(d->enc_vel * 1000.0f);
}

// DC版のフレーム処理:読み出し要求なら返信値を作って1を返す
static int dc_handle(uint32_t can_id, const uint8_t *data, int dlc, uint32_t *rid, int32_t *rval)
{
    uint32_t motor_id = can_id & 0x00F;
    if (dlc < 1 || motor_id >= MOTOR_COUNT) {
        return 0;
    }
    struct dc_board *d = &dcs[motor_id];
    if (data[0] == CURRENT_POS_ADDR || data[0] == CURRENT_SPEED_ADDR || data[0] == CURRENT_POT_ADDR) {
        *rid = can_id + 4;
        *rval = dc_read(d, data[0]);
        return 1;
    }
    int32_t target = 0;
    if (dji_read_target(data, dlc, &target) != 0) {
        return 0;
    }
    dc_write(d, data[0], target);
    return 0;
}

// DC版の1モーター分を初期化する
static void init_dc_motor(struct dc_board *d, int has_pot)
{
    memset(d, 0, sizeof(*d));
    d->pot_offset = 1500.0f;
    d->pot_sign = 1.0f;
    d->pot_min_seen = 1500.0f;
    d->pot_max_seen = 1500.0f;
    d->has_pot = has_pot;
    d->polarity = 1.0f;
    init_pos_pid(0, 0, 0, DC_MAX_PWM, DC_MAX_I, &d->pos_pid);
    init_vel_pid(0, 0, 0, DC_MAX_PWM, &d->vel_pid);
    init_feedforward(0, 0, &d->ff);
}

// シミュレーションするボード(0:DC、1:M3508、2:M2006、3:ポテンショ付きDC)を選び、4モーター分を初期化する
extern "C" void sim_init(int type)
{
    board_type = type;
    int has_pot = 0;
    if (type == 3) {
        board_type = 0;
        has_pot = 1;
    }
    for (int i = 0; i < MOTOR_COUNT; i++) {
        init_dc_motor(&dcs[i], has_pot);
        if (type == 2) {
            model_init_m2006(&dji_models[i]);
            dji_init_motor(i + 1, DJI_M2006, &djis[i]);
        } else {
            model_init_m3508(&dji_models[i]);
            dji_init_motor(i + 1, DJI_M3508, &djis[i]);
        }
        dji_motors[i] = &djis[i];
        memset(&mechs[i], 0, sizeof(mechs[i]));
    }
}

// このボードのCAN ID基準値(0x10の倍数)を設定する
extern "C" void sim_set_board_id(uint32_t id)
{
    board_id = id;
}

// PCからの1フレームを、ハードウェアフィルタと同じ条件で選び、ボードの受信処理に渡す
extern "C" int sim_handle(uint32_t can_id, const uint8_t *data, int dlc, uint32_t *rid, int32_t *rval)
{
    if ((can_id & BOARD_ID_MASK) != board_id) {
        return 0;
    }
    if (board_type == 0) {
        return dc_handle(can_id, data, dlc, rid, rval);
    }
    return dji_handle_pc_frame(can_id, data, dlc, dji_motors, rid, rval);
}

// 本当の出力軸の角度[deg]を返す
static float true_out_deg(int motor)
{
    if (board_type == 0) {
        return dcs[motor].theta * 180.0f / (float)M_PI;
    }
    return dji_models[motor].theta * 180.0f / (float)M_PI / dji_models[motor].gear;
}

// 機構の動いた範囲を記録し、機械的な端を超えたら壊れたことを記録して止める(センサーの種類に関係しない端)
static void check_mech_range(int motor)
{
    struct mech_range *r = &mechs[motor];
    if (!r->enabled) {
        return;
    }
    float angle = true_out_deg(motor);
    if (angle < r->min_seen) {
        r->min_seen = angle;
    }
    if (angle > r->max_seen) {
        r->max_seen = angle;
    }
    if (angle >= r->low - MECH_TOLERANCE && angle <= r->high + MECH_TOLERANCE) {
        return;
    }
    r->broken = 1;
    if (board_type == 0) {
        dcs[motor].omega = 0.0f;
    } else {
        dji_models[motor].omega = 0.0f;
    }
}

// DJIボードの4モーターを1 ms進める
static void dji_step_1ms()
{
    uint8_t data[8];
    for (int i = 0; i < MOTOR_COUNT; i++) {
        model_feedback(&dji_models[i], data);
        dji_parse_feedback(data, now_ms, &djis[i].fb);
        int16_t out = dji_update_control(&djis[i], now_ms, 0.001f);
        for (int s = 0; s < SUBSTEPS; s++) {
            model_step(&dji_models[i], out, 0.001f / SUBSTEPS);
        }
        check_mech_range(i);
    }
}

// DCボードの4モーターを1 ms進める(制御は10 msごと)
static void dc_step_1ms()
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (now_ms % DC_PERIOD_MS == 0) {
            dc_control(&dcs[i], DC_PERIOD_MS / 1000.0f);
        }
        for (int s = 0; s < SUBSTEPS; s++) {
            dc_motor_step(&dcs[i], 0.001f / SUBSTEPS);
        }
        check_mech_range(i);
    }
}

// シミュレーションをn ms進める
extern "C" void sim_step(int n)
{
    for (int k = 0; k < n; k++) {
        if (board_type == 0) {
            dc_step_1ms();
        } else {
            dji_step_1ms();
        }
        now_ms++;
    }
}

// 本当の出力軸の角度[deg]と速度[rps]を返す(テストで、ファームウェアの読みと比べるため)
extern "C" void sim_true_state(int motor, float *pos_deg, float *vel_rps)
{
    *pos_deg = true_out_deg(motor);
    if (board_type == 0) {
        *vel_rps = dcs[motor].omega / (2.0f * (float)M_PI);
        return;
    }
    *vel_rps = dji_models[motor].omega / (2.0f * (float)M_PI) / dji_models[motor].gear;
}

// 指定したモーターのポテンショの初期角度と、モーターの回転に対する向きを設定する(テスト用)
extern "C" void sim_set_pot_n(int motor, float offset, float sign)
{
    dcs[motor].pot_offset = offset;
    dcs[motor].pot_sign = sign;
    dcs[motor].pot_min_seen = offset;
    dcs[motor].pot_max_seen = offset;
}

// モーター0のポテンショの初期角度と向きを設定する(テスト用)
extern "C" void sim_set_pot(float offset, float sign)
{
    sim_set_pot_n(0, offset, sign);
}

// 指定したモーターのポテンショが壊れたか、動いた範囲の最小・最大を返す
extern "C" int sim_pot_report_n(int motor, float *low, float *high)
{
    *low = dcs[motor].pot_min_seen;
    *high = dcs[motor].pot_max_seen;
    return dcs[motor].pot_broken;
}

// モーター0のポテンショが動いた範囲の最小値を返す
extern "C" float sim_pot_min_seen()
{
    return dcs[0].pot_min_seen;
}

// モーター0のポテンショが動いた範囲の最大値を返す
extern "C" float sim_pot_max_seen()
{
    return dcs[0].pot_max_seen;
}

// モーター0のポテンショが機械的な端を超えたか(壊れたか)を返す
extern "C" int sim_pot_broken()
{
    return dcs[0].pot_broken;
}

// モーター0のポテンショの本当の角度を返す
extern "C" float sim_pot_angle()
{
    return pot_true_angle(&dcs[0]);
}

// 指定したモーターのドライバの種類(DRIVER_CYTRON か DRIVER_IBT2)を設定する
extern "C" void sim_set_driver(int motor, int driver)
{
    dcs[motor].driver = driver;
}

// 指定したモーターの配線の向き(1:そのまま、-1:モーターの線が逆)を設定する
extern "C" void sim_set_polarity(int motor, float polarity)
{
    dcs[motor].polarity = polarity;
}

// 指定したモーターの機構の端を、今の本当の角度からの相対[deg]で設定する(テスト用)
extern "C" void sim_set_mech_range(int motor, float low, float high)
{
    float now = true_out_deg(motor);
    mechs[motor].enabled = 1;
    mechs[motor].origin = now;
    mechs[motor].low = now + low;
    mechs[motor].high = now + high;
    mechs[motor].min_seen = now;
    mechs[motor].max_seen = now;
    mechs[motor].broken = 0;
}

// 指定したモーターの機構が壊れたか、動いた範囲の最小・最大を、端を設定したときの角度からの相対で返す
extern "C" int sim_mech_report(int motor, float *low, float *high)
{
    float origin = mechs[motor].origin;
    *low = mechs[motor].min_seen - origin;
    *high = mechs[motor].max_seen - origin;
    return mechs[motor].broken;
}

// 人が手で回したように、出力軸を少しだけ回す(DJIは1 msで半回転未満になるよう、小さく分けて呼ぶ)
extern "C" void sim_hand_move(int motor, float delta_deg)
{
    float rad = delta_deg * (float)M_PI / 180.0f;
    if (board_type == 0) {
        dcs[motor].theta += rad;
        dcs[motor].omega = 0.0f;
        dcs[motor].count = (int64_t)floorf(dcs[motor].theta / (2.0f * (float)M_PI) * DC_ENC_RES);
        return;
    }
    dji_models[motor].theta += rad * dji_models[motor].gear;
    dji_models[motor].omega = 0.0f;
}

// DCモーターの電源電圧[V]を変える(バッテリーの電圧が変わったときの試験用)
extern "C" void sim_set_battery(float volt)
{
    dc_vbat = volt;
}

// 指定したモーターの前送りの係数を返す(テスト用)
extern "C" void sim_ff_gains(int motor, float *vel_gain, float *acc_gain)
{
    *vel_gain = dcs[motor].ff.vel_gain;
    *acc_gain = dcs[motor].ff.acc_gain;
}
