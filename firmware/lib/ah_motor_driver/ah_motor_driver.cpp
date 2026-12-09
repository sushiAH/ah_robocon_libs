#include <ah_motor_driver.h>

// ピンにLEDCチャンネル(20kHz, 10bit)を割り当てる(Cytron:pin_aがPWM・pin_bが方向、IBT-2:pin_aがRPWM・pin_bがLPWM)
void init_motor(const int type, const int pin_a, const int pin_b, const int channel, struct motor_driver *driver)
{
    driver->type = type;
    driver->pin_a = pin_a;
    driver->pin_b = pin_b;
    driver->channel_a = channel;
    driver->channel_b = channel + MOTOR_SECOND_CHANNEL_OFFSET;
    driver->motor_rot_dir = 0;

    pinMode(pin_a, OUTPUT);
    pinMode(pin_b, OUTPUT);
    ledcSetup(driver->channel_a, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    ledcAttachPin(pin_a, driver->channel_a);
    ledcWrite(driver->channel_a, 0);
    if (type == DRIVER_IBT2) {
        ledcSetup(driver->channel_b, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
        ledcAttachPin(pin_b, driver->channel_b);
        ledcWrite(driver->channel_b, 0);
        return;
    }
    digitalWrite(pin_b, LOW);
}

// 符号付きPWMを、ドライバの種類に応じて2本のピンに出力する
void write_to_motor(int pwm, struct motor_driver *driver)
{
    struct motor_output out = calc_motor_output(driver->type, pwm, driver->motor_rot_dir);
    ledcWrite(driver->channel_a, out.duty_a);
    if (driver->type == DRIVER_IBT2) {
        ledcWrite(driver->channel_b, out.duty_b);
        return;
    }
    digitalWrite(driver->pin_b, out.duty_b);
}
