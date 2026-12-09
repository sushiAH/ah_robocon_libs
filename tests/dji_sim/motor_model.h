#ifndef MOTOR_MODEL_H
#define MOTOR_MODEL_H
#include <stdint.h>

struct motor_model {
    float gear;
    float kt_rotor;
    float amp_per_raw;
    float max_raw;
    float j_rotor;
    float j_load_out;
    float b_rotor;
    float omega_max;
    float tau_current;
    float current_a;
    float theta;
    float omega;
    float load_torque_out;
};

void model_init_m3508(struct motor_model *m);
void model_init_m2006(struct motor_model *m);
void model_step(struct motor_model *m, int16_t command_raw, float dt);
void model_feedback(struct motor_model *m, uint8_t *data);
#endif
