#ifndef AH_MOTOR_DRIVER_H
#define AH_MOTOR_DRIVER_H

#include <Arduino.h>
#include <ah_motor_output.h>

#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_BITS 10
#define MOTOR_SECOND_CHANNEL_OFFSET 8

struct motor_driver {
    int type;
    int pin_a;
    int pin_b;
    int channel_a;
    int channel_b;

    int motor_rot_dir;
};

void init_motor(const int type, const int pin_a, const int pin_b, const int channel, struct motor_driver *driver);
void write_to_motor(const int pwm, struct motor_driver *driver);

#endif
