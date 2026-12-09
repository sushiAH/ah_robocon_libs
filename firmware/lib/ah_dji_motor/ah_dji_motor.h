#ifndef AH_DJI_MOTOR_H
#define AH_DJI_MOTOR_H

#include <stdint.h>

#define DJI_MAX_MOTORS 8
#define DJI_COUNTS_PER_REV 8192
#define DJI_OFFLINE_MS 100
#define DJI_FEEDBACK_BASE_ID 0x200
#define DJI_COMMAND_ID_LOW 0x200
#define DJI_COMMAND_ID_HIGH 0x1FF

#define DJI_M3508 0
#define DJI_M2006 1

#define DJI_M3508_GEAR_RATIO (3591.0f / 187.0f)
#define DJI_M2006_GEAR_RATIO 36.0f
#define DJI_M3508_MAX_CURRENT 16384
#define DJI_M2006_MAX_CURRENT 10000

struct dji_pid {
    float kp;
    float ki;
    float kd;
    float i_limit;
    float out_limit;
    float integral;
    float pre_error;
};

struct dji_feedback {
    uint16_t angle;
    int16_t rpm;
    int16_t current;
    uint8_t temperature;
    int64_t count;
    uint16_t last_angle;
    uint32_t last_update_ms;
    uint8_t received;
};

struct dji_motor {
    int esc_id;
    int type;
    float gear_ratio;
    int max_current;

    struct dji_feedback fb;

    uint8_t mode;
    uint8_t pre_mode;
    uint8_t rot_dir;
    uint8_t online;
    float goal_pos;
    float goal_vel;
    int32_t goal_current;
    int64_t origin_count;
    float limit_min;
    float limit_max;

    struct dji_pid pos_pid;
    struct dji_pid vel_pid;
    float max_vel;
    float max_acc;
    float smooth_target;
    float v_state;

    int16_t output_current;
};

void dji_lock();
void dji_unlock();

void dji_init_motor(int esc_id, int type, struct dji_motor *m);

void dji_parse_feedback(const uint8_t *data, uint32_t now_ms, struct dji_feedback *fb);
int dji_feedback_id(int esc_id);

float dji_calc_pos_deg(struct dji_motor *m);
float dji_calc_vel_rps(struct dji_motor *m);
int16_t dji_update_control(struct dji_motor *m, uint32_t now_ms, float dt);
void dji_pack_currents(const int16_t *currents, uint8_t *data);

void dji_set_mode(uint8_t mode, struct dji_motor *m);
void dji_set_pos(float goal_pos, struct dji_motor *m);
void dji_set_vel(float goal_vel, struct dji_motor *m);
void dji_set_current(int32_t goal_current, struct dji_motor *m);
void dji_set_pos_p_gain(float gain, struct dji_motor *m);
void dji_set_pos_i_gain(float gain, struct dji_motor *m);
void dji_set_pos_d_gain(float gain, struct dji_motor *m);
void dji_set_vel_p_gain(float gain, struct dji_motor *m);
void dji_set_vel_i_gain(float gain, struct dji_motor *m);
void dji_set_vel_d_gain(float gain, struct dji_motor *m);
void dji_set_rot_dir(uint8_t rot_dir, struct dji_motor *m);
void dji_set_profile_vel(float max_vel, struct dji_motor *m);
void dji_set_profile_accel(float max_acc, struct dji_motor *m);
void dji_set_limit_min(float angle, struct dji_motor *m);
void dji_set_limit_max(float angle, struct dji_motor *m);
float dji_get_current_pos(struct dji_motor *m);
float dji_get_current_vel(struct dji_motor *m);

#endif
