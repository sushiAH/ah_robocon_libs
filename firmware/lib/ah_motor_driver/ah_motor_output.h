#ifndef AH_MOTOR_OUTPUT_H
#define AH_MOTOR_OUTPUT_H

#define DRIVER_CYTRON 0
#define DRIVER_IBT2 1
#define MOTOR_PWM_MAX 1023

struct motor_output {
    int duty_a;
    int duty_b;
};

struct motor_output calc_motor_output(int driver_type, int pwm, int rot_dir);

#endif
