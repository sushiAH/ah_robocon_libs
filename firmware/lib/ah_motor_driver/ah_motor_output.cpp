#include <ah_motor_output.h>

// デューティを 0〜MOTOR_PWM_MAX に収める
static int clamp_duty(int duty)
{
    if (duty > MOTOR_PWM_MAX) {
        return MOTOR_PWM_MAX;
    }
    if (duty < 0) {
        return 0;
    }
    return duty;
}

// 符号付きPWMと回転方向から、ドライバの2本のピンに出す値を求める(Cytron:PWMと方向、IBT-2:RPWMとLPWM)
struct motor_output calc_motor_output(int driver_type, int pwm, int rot_dir)
{
    struct motor_output out = {0, 0};
    if (rot_dir == 1) {
        pwm = -pwm;
    }
    if (driver_type == DRIVER_IBT2) {
        if (pwm > 0) {
            out.duty_a = clamp_duty(pwm);
        } else {
            out.duty_b = clamp_duty(-pwm);
        }
        return out;
    }
    if (pwm < 0) {
        out.duty_a = clamp_duty(-pwm);
        out.duty_b = 1;
        return out;
    }
    out.duty_a = clamp_duty(pwm);
    return out;
}
