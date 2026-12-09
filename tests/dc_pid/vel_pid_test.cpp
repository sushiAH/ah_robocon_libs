#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <ah_motor_output.h>
#include <ah_pid_controller.h>

#define PERIOD 0.01f
#define STEPS 600
#define PLANT_GAIN 0.005f
#define PLANT_TAU 0.03f
#define SUBSTEPS 10

struct test_case {
    const char *name;
    float kp;
    float ki;
    float target;
    float max_error;
};

// PWMから速度[rps]までを一次遅れとして、速度PIDで6秒間制御したあとの偏差を返す
static float run_case(const struct test_case *c)
{
    struct vel_pid_controller pid;
    float vel = 0.0f;
    int pwm = 0;

    init_vel_pid(c->kp, c->ki, 0.0f, 1000, &pid);
    for (int k = 0; k < STEPS; k++) {
        pwm = calc_vel_pid(c->target, vel, PERIOD, &pid);
        for (int s = 0; s < SUBSTEPS; s++) {
            vel += (PLANT_GAIN * pwm - vel) * (PERIOD / SUBSTEPS) / PLANT_TAU;
        }
    }
    return c->target - vel;
}

// 前送りの係数が0なら、新しい制御関数が以前の関数と同じ出力になるかを確かめる
static int check_zero_ff_matches_old()
{
    struct vel_pid_controller a;
    struct vel_pid_controller b;
    struct pos_pid_controller pa;
    struct pos_pid_controller pb;
    struct feedforward ff;

    init_vel_pid(120.0f, 3000.0f, 1.0f, 1000, &a);
    init_vel_pid(120.0f, 3000.0f, 1.0f, 1000, &b);
    init_pos_pid(8.0f, 20.0f, 0.2f, 1000, 1000, &pa);
    init_pos_pid(8.0f, 20.0f, 0.2f, 1000, 1000, &pb);
    pa.max_vel = 360.0f;
    pa.max_acc = 1440.0f;
    pb.max_vel = 360.0f;
    pb.max_acc = 1440.0f;
    init_feedforward(0.0f, 0.0f, &ff);
    for (int k = 0; k < 300; k++) {
        float meas = 0.8f * sinf(k * 0.05f);
        float goal = 1.0f;
        if (k > 150) {
            goal = -0.5f;
        }
        if (calc_vel_pid(goal, meas, PERIOD, &a) != calc_vel_control(goal, meas, PERIOD, &b, &ff)) {
            return 0;
        }
        update_profile_vel(90.0f, PERIOD, &pa);
        int old_out = calc_pos_pid(pa.current_smooth_target, meas * 50.0f, PERIOD, &pa);
        if (old_out != calc_pos_control(90.0f, meas * 50.0f, PERIOD, &pb, &ff)) {
            return 0;
        }
    }
    return 1;
}

// 前送りを合わせると、速度の目標を急に変えてもオーバーシュートせずに追従するかを確かめる
static float run_ff_overshoot()
{
    struct vel_pid_controller pid;
    struct feedforward ff;
    float vel = 0.0f;
    float peak = 0.0f;

    init_vel_pid(100.0f, 3000.0f, 0.0f, 1000, &pid);
    init_feedforward(1.0f / PLANT_GAIN, 0.0f, &ff);
    for (int k = 0; k < STEPS; k++) {
        int pwm = calc_vel_control(1.0f, vel, PERIOD, &pid, &ff);
        for (int s = 0; s < SUBSTEPS; s++) {
            vel += (PLANT_GAIN * pwm - vel) * (PERIOD / SUBSTEPS) / PLANT_TAU;
        }
        if (vel > peak) {
            peak = vel;
        }
    }
    return (peak - 1.0f) * 100.0f;
}

// 範囲制限が、端に達したら進む向きの出力だけを0にし、目標を範囲に収めるか、目標が来るまで今の角度を保つかを確かめる
static int check_range_limit()
{
    int ok = 1;
    ok = ok && limit_output_by_range(300, 2000.0f, 500.0f, 2500.0f) == 300;
    ok = ok && limit_output_by_range(300, 2500.0f, 500.0f, 2500.0f) == 0;
    ok = ok && limit_output_by_range(-300, 2500.0f, 500.0f, 2500.0f) == -300;
    ok = ok && limit_output_by_range(-300, 480.0f, 500.0f, 2500.0f) == 0;
    ok = ok && limit_output_by_range(300, 480.0f, 500.0f, 2500.0f) == 300;
    ok = ok && clamp_goal_to_range(3000.0f, 500.0f, 2500.0f) == 2500.0f;
    ok = ok && clamp_goal_to_range(0.0f, 500.0f, 2500.0f) == 500.0f;
    ok = ok && clamp_goal_to_range(1200.0f, 500.0f, 2500.0f) == 1200.0f;
    uint8_t goal_set = 0;
    ok = ok && hold_goal_until_set(0.0f, 1500.0f, &goal_set) == 1500.0f && goal_set == 1;
    ok = ok && hold_goal_until_set(1800.0f, 1500.0f, &goal_set) == 1800.0f;
    return ok;
}

// 以前の write_to_motor と同じ規則で、Cytronの方向ピンの値を返す(比較用)
static int old_cytron_dir(int pwm, int rot_dir)
{
    if (rot_dir == 0) {
        return pwm < 0;
    }
    return pwm > 0;
}

// Cytronの出力が以前と同じか、IBT-2の出力が「正はRPWM、負はLPWM」になるかを確かめる
static int check_motor_output()
{
    int ok = 1;
    for (int rot_dir = 0; rot_dir <= 1; rot_dir++) {
        for (int pwm = -1000; pwm <= 1000; pwm += 7) {
            struct motor_output c = calc_motor_output(DRIVER_CYTRON, pwm, rot_dir);
            ok = ok && c.duty_a == abs(pwm) && c.duty_b == old_cytron_dir(pwm, rot_dir);
            struct motor_output b = calc_motor_output(DRIVER_IBT2, pwm, rot_dir);
            int signed_pwm = pwm;
            if (rot_dir == 1) {
                signed_pwm = -pwm;
            }
            ok = ok && b.duty_a == (signed_pwm > 0) * signed_pwm && b.duty_b == (signed_pwm < 0) * -signed_pwm;
        }
    }
    ok = ok && calc_motor_output(DRIVER_IBT2, 5000, 0).duty_a == MOTOR_PWM_MAX;
    ok = ok && calc_motor_output(DRIVER_CYTRON, -5000, 0).duty_a == MOTOR_PWM_MAX;
    return ok;
}

// 定常偏差、前送り、ポテンショの範囲制限、モータードライバの出力の計算を確かめる
int main()
{
    struct test_case cases[] = {
        {"small ki (old floor 0.2 rps)", 100.0f, 500.0f, 1.0f, 0.01f},
        {"small target 0.05 rps", 100.0f, 2000.0f, 0.05f, 0.005f},
        {"negative target", 100.0f, 500.0f, -0.7f, 0.01f},
        {"tuned gains", 119.0f, 4151.0f, 1.5f, 0.01f},
    };
    int failures = 0;
    int n = sizeof(cases) / sizeof(cases[0]);

    for (int i = 0; i < n; i++) {
        float err = run_case(&cases[i]);
        if (fabsf(err) <= cases[i].max_error) {
            printf("PASS  %-30s error = %+.4f rps\n", cases[i].name, err);
        } else {
            printf("FAIL  %-30s error = %+.4f rps\n", cases[i].name, err);
            failures++;
        }
    }
    if (check_zero_ff_matches_old()) {
        printf("PASS  feedforward 0 gives the same output as before\n");
    } else {
        printf("FAIL  feedforward 0 gives the same output as before\n");
        failures++;
    }
    float overshoot = run_ff_overshoot();
    if (overshoot < 2.0f) {
        printf("PASS  velocity step with feedforward  overshoot = %.2f %%\n", overshoot);
    } else {
        printf("FAIL  velocity step with feedforward  overshoot = %.2f %%\n", overshoot);
        failures++;
    }
    if (check_range_limit()) {
        printf("PASS  potentiometer range limit\n");
    } else {
        printf("FAIL  potentiometer range limit\n");
        failures++;
    }
    if (check_motor_output()) {
        printf("PASS  motor driver output (Cytron same as before, IBT-2 RPWM/LPWM)\n");
    } else {
        printf("FAIL  motor driver output (Cytron same as before, IBT-2 RPWM/LPWM)\n");
        failures++;
    }
    printf("failures: %d\n", failures);
    return failures;
}
