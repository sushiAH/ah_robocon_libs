#ifndef AH_PID_CONTROLLER_H
#define AH_PID_CONTROLLER_H

#include <stdint.h>

struct pos_pid_controller {
    float kp, ki, kd;
    int max_output_pwm;
    int max_i_value;
    float max_vel;
    float max_acc;

    unsigned int pre_time;
    float pre_error;
    float pre_i_value;
    float v_state;
    float current_smooth_target;

    int pre_pos_pid;
};

void init_pos_pid(const float kp, const float ki, const float kd, const int max_output_pwm, const int max_i_value,
                  pos_pid_controller *p);

float calc_pos_p(float target, float current, const float kp);

float calc_pos_i(float target, float current, float dt, float pre_i_value, const float ki, const int max_i_value);

float calc_pos_d(float target, float current, float dt, float pre_error, const float kd);

int calc_pos_pid(float target, float current, float dt, pos_pid_controller *p);

int calc_pos_pid_ff(float target, float current, float ff, float dt, pos_pid_controller *p);

void reset_pos_pid(pos_pid_controller *pos_pid);

struct vel_pid_controller {
    float kp, ki, kd;
    int max_output_pwm;

    unsigned int pre_time;
    float pre_error;
    float pre_pre_error;
    float pre_target;
    float pre_vel_pid;
};

void init_vel_pid(const float kp, const float ki, const float kd, const int max_output_pwm, vel_pid_controller *p);

float calc_vel_p(float error, float pre_error, const float kp);

float calc_vel_i(float error, float dt, const float ki);

float calc_vel_d(float error, float pre_error, float pre_pre_error, const float kd);

int calc_vel_pid(float target, float current, float dt, vel_pid_controller *p);

int calc_vel_pid_ff(float target, float current, float ff, float p_weight, float dt, vel_pid_controller *p);

void reset_vel_pid(vel_pid_controller *vel_pid);

float calc_profile_vel(float pc_goal, float current_smooth_target, float *v_state,
                       float max_vel, float max_acc, float dt);

void update_profile_vel(float pc_goal, float dt, pos_pid_controller *pos_pid);

struct feedforward {
    float vel_gain;
    float acc_gain;
    float pre_v_ref;
};

void init_feedforward(float vel_gain, float acc_gain, struct feedforward *ff);
void reset_feedforward(struct feedforward *ff);
float calc_feedforward(float v_ref, float a_ref, const struct feedforward *ff);
int calc_pos_control(float goal, float current, float dt, pos_pid_controller *p, struct feedforward *ff);
int calc_vel_control(float goal, float current, float dt, vel_pid_controller *p, struct feedforward *ff);

int limit_output_by_range(int output, float angle, float min_angle, float max_angle);
float clamp_goal_to_range(float goal, float min_angle, float max_angle);
float hold_goal_until_set(float goal, float current, uint8_t *goal_set);
#endif
