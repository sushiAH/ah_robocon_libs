#include "ah_pid_controller.h"

#include <Arduino.h>

// 位置型PIDのゲイン・出力上限・プロファイル設定を初期化し、内部状態をリセットする
void init_pos_pid(const float kp, const float ki, const float kd, const int max_output_pwm, const int max_i_value,
                  pos_pid_controller *p)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->max_output_pwm = max_output_pwm;
    p->max_i_value = max_i_value;
    p->max_vel = 0.00;
    p->max_acc = 0.00;

    reset_pos_pid(p);
}

// 位置型PIDのP項を計算する
float calc_pos_p(float target, float current, const float kp)
{
    float error = target - current;
    float pos_p = kp * error;

    return pos_p;
}

// 位置型PIDのI項を積算し、上下限でクリップする
float calc_pos_i(float target, float current, float dt, float pre_i_value, const float ki, const int max_i_value)
{
    float error = target - current;

    float pos_i = pre_i_value + ki * error * dt;

    if (pos_i > max_i_value) {
        pos_i = max_i_value;
    }

    if (pos_i < -max_i_value) {
        pos_i = -max_i_value;
    }

    return pos_i;
}

// 位置型PIDのD項を偏差の差分から計算する
float calc_pos_d(float target, float current, float dt, float pre_error, const float kd)
{
    float error = target - current;
    float pos_d = kd * ((error - pre_error) / dt);

    return pos_d;
}

// P・I・D項と前送りを合計して出力上限でクリップし、次回用の偏差とI値を保存する
int calc_pos_pid_ff(float target, float current, float ff, float dt, pos_pid_controller *p)
{
    float pos_p = calc_pos_p(target, current, p->kp);
    float pos_i = calc_pos_i(target, current, dt, p->pre_i_value, p->ki, p->max_i_value);
    float pos_d = calc_pos_d(target, current, dt, p->pre_error, p->kd);

    int pos_pid = int(pos_p + pos_i + pos_d + ff);

    if (pos_pid > p->max_output_pwm) {
        pos_pid = p->max_output_pwm;
    }
    if (pos_pid < -p->max_output_pwm) {
        pos_pid = -p->max_output_pwm;
    }

    p->pre_error = target - current;
    p->pre_i_value = pos_i;
    p->pre_pos_pid = pos_pid;

    return pos_pid;
}

// 前送りなしで位置型PIDを計算する
int calc_pos_pid(float target, float current, float dt, pos_pid_controller *p)
{
    return calc_pos_pid_ff(target, current, 0.0f, dt, p);
}

// 速度型PIDのゲインと出力上限を初期化し、内部状態をリセットする
void init_vel_pid(const float kp, const float ki, const float kd, const int max_output_pwm, vel_pid_controller *p)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->max_output_pwm = max_output_pwm;

    reset_vel_pid(p);
}

// 速度型PIDのP項(偏差の1階差分)を計算する
float calc_vel_p(float error, float pre_error, const float kp)
{
    float vel_p = kp * (error - pre_error);
    return vel_p;
}

// 速度型PIDのI項(偏差×時間)を計算する
float calc_vel_i(float error, float dt, const float ki)
{
    float vel_i = ki * (error)*dt;
    return vel_i;
}

// 速度型PIDのD項(偏差の2階差分)を計算する
float calc_vel_d(float error, float pre_error, float pre_pre_error, const float kd)
{
    float vel_d = kd * (error - 2 * pre_error + pre_pre_error);
    return vel_d;
}

// PID分の前回出力(小数)に増分と前送りを足してクリップし、飽和した分はPID分から差し引いて四捨五入した整数を返す
int calc_vel_pid_ff(float target, float current, float ff, float p_weight, float dt, vel_pid_controller *p)
{
    float error = target - current;
    float target_change = target - p->pre_target;

    float vel_p = calc_vel_p(error, p->pre_error, p->kp) - (1.0f - p_weight) * p->kp * target_change;
    float vel_i = calc_vel_i(error, dt, p->ki);
    float vel_d = calc_vel_d(error, p->pre_error, p->pre_pre_error, p->kd);

    float output = p->pre_vel_pid + vel_p + vel_i + vel_d + ff;

    if (output > p->max_output_pwm) {
        output = p->max_output_pwm;
    }
    if (output < -p->max_output_pwm) {
        output = -p->max_output_pwm;
    }

    p->pre_pre_error = p->pre_error;
    p->pre_error = error;
    p->pre_target = target;
    p->pre_vel_pid = output - ff;

    return (int)lroundf(output);
}

// 前送りなしで速度型PIDを計算する
int calc_vel_pid(float target, float current, float dt, vel_pid_controller *p)
{
    return calc_vel_pid_ff(target, current, 0.0f, 1.0f, dt, p);
}

// 位置型PIDの内部状態だけを初期化する(ゲインとプロファイル設定は保持)
void reset_pos_pid(pos_pid_controller *pos_pid)
{
    pos_pid->pre_time = 0;
    pos_pid->pre_error = 0.00;
    pos_pid->pre_i_value = 0.00;
    pos_pid->pre_pos_pid = 0;
    pos_pid->current_smooth_target = 0.00;
    pos_pid->v_state = 0.00;
}

// 速度型PIDの内部状態を初期化する
void reset_vel_pid(vel_pid_controller *vel_pid)
{
    vel_pid->pre_time = 0;
    vel_pid->pre_error = 0.00;
    vel_pid->pre_pre_error = 0.00;
    vel_pid->pre_vel_pid = 0.0f;
    vel_pid->pre_target = 0.0f;
}

// 台形速度プロファイルで、目標値へ向かう次周期の滑らかな目標位置を計算する
float calc_profile_vel(float pc_goal, float current_smooth_target, float *v_state,
                       float max_vel, float max_acc, float dt)
{
    if (max_vel <= 0.0f || max_acc <= 0.0f) {
        *v_state = 0.0f;
        return pc_goal;
    }

    float distance_to_go = pc_goal - current_smooth_target;

    if (fabsf(distance_to_go) < 20.0f) {
        *v_state = 0;
        return pc_goal;
    }

    float stop_distance = (*v_state * *v_state) / (2.0f * max_acc);

    if (distance_to_go > 0) {
        if (distance_to_go > stop_distance) {
            *v_state += max_acc * dt;
        } else {
            *v_state -= max_acc * dt;
        }
    } else if (distance_to_go < 0) {
        if (fabsf(distance_to_go) > stop_distance) {
            *v_state -= max_acc * dt;
        } else {
            *v_state += max_acc * dt;
        }
    }

    if (*v_state > max_vel)
        *v_state = max_vel;
    if (*v_state < -max_vel)
        *v_state = -max_vel;

    float next_smooth_target = current_smooth_target + (*v_state * dt);

    return next_smooth_target;
}

// 台形速度プロファイルを1周期進めて、平滑化した目標位置を更新する
void update_profile_vel(float pc_goal, float dt, pos_pid_controller *pos_pid)
{
    pos_pid->current_smooth_target = calc_profile_vel(pc_goal, pos_pid->current_smooth_target, &pos_pid->v_state, pos_pid->max_vel, pos_pid->max_acc, dt);
}

// 前送りの係数を設定し、内部状態をリセットする
void init_feedforward(float vel_gain, float acc_gain, struct feedforward *ff)
{
    ff->vel_gain = vel_gain;
    ff->acc_gain = acc_gain;
    reset_feedforward(ff);
}

// 前送りの内部状態(前回の目標速度)だけを0に戻す
void reset_feedforward(struct feedforward *ff)
{
    ff->pre_v_ref = 0.0f;
}

// 目標速度[rps]と目標加速度[rps/s]から、前送りのPWMを計算する
float calc_feedforward(float v_ref, float a_ref, const struct feedforward *ff)
{
    return ff->vel_gain * v_ref + ff->acc_gain * a_ref;
}

// プロファイルの速度の変化から目標加速度を求め、最大加速度で制限する
static float calc_profile_accel(float v_ref, float dt, float max_acc_rps, struct feedforward *ff)
{
    float a_ref = (v_ref - ff->pre_v_ref) / dt;
    ff->pre_v_ref = v_ref;
    if (a_ref > max_acc_rps) {
        return max_acc_rps;
    }
    if (a_ref < -max_acc_rps) {
        return -max_acc_rps;
    }
    return a_ref;
}

// 台形プロファイルを1周期進め、プロファイルの速度・加速度の前送りを足して位置PIDを計算する
int calc_pos_control(float goal, float current, float dt, pos_pid_controller *p, struct feedforward *ff)
{
    update_profile_vel(goal, dt, p);
    float v_ref = p->v_state / 360.0f;
    float a_ref = calc_profile_accel(v_ref, dt, p->max_acc / 360.0f, ff);
    float u_ff = calc_feedforward(v_ref, a_ref, ff);
    return calc_pos_pid_ff(p->current_smooth_target, current, u_ff, dt, p);
}

// 目標速度の前送りを足して速度PIDを計算する(前送りがあるときは、目標の変化にP項を効かせない)
int calc_vel_control(float goal, float current, float dt, vel_pid_controller *p, struct feedforward *ff)
{
    float u_ff = calc_feedforward(goal, 0.0f, ff);
    float p_weight = 1.0f;
    if (ff->vel_gain != 0.0f) {
        p_weight = 0.0f;
    }
    return calc_vel_pid_ff(goal, current, u_ff, p_weight, dt, p);
}

// 角度が最大角度以上なら正の出力を、最小角度以下なら負の出力を0にする(正の出力で角度が増える向きが前提)
int limit_output_by_range(int output, float angle, float min_angle, float max_angle)
{
    if (angle >= max_angle && output > 0) {
        return 0;
    }
    if (angle <= min_angle && output < 0) {
        return 0;
    }
    return output;
}

// 目標角度を、最小角度〜最大角度の範囲に収める
float clamp_goal_to_range(float goal, float min_angle, float max_angle)
{
    if (goal > max_angle) {
        return max_angle;
    }
    if (goal < min_angle) {
        return min_angle;
    }
    return goal;
}

// まだ目標が送られていなければ、今の角度を目標にして「送られた」印を付ける(モードに入った直後に動き出さないため)
float hold_goal_until_set(float goal, float current, uint8_t *goal_set)
{
    if (*goal_set) {
        return goal;
    }
    *goal_set = 1;
    return current;
}
