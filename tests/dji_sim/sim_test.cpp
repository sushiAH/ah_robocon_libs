#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motor_model.h"
#include <ah_dji_motor.h>
#include <ah_control_table.h>
#include <ah_dji_table.h>
#include <operating_mode.h>

// テストではロック不要
void dji_lock()
{
}

// テストではロック不要
void dji_unlock()
{
}

struct harness {
    struct motor_model model;
    struct dji_motor m;
    uint32_t now_ms;
    int feedback_on;
    int16_t last_out;
};

static int failures = 0;

// 結果を表示し、失敗なら数える
static void check(const char *name, int ok, const char *detail)
{
    if (ok) {
        printf("[PASS] %s  %s\n", name, detail);
        return;
    }
    printf("[FAIL] %s  %s\n", name, detail);
    failures++;
}

// モーターモデルと制御構造体を初期化する
static void setup_h(struct harness *h, int type)
{
    if (type == DJI_M3508) {
        model_init_m3508(&h->model);
    } else {
        model_init_m2006(&h->model);
    }
    dji_init_motor(1, type, &h->m);
    h->now_ms = 1000;
    h->feedback_on = 1;
    h->last_out = 0;
}

// 1msごとにフィードバック→制御→モデルを指定回数進める
static void step_ms(struct harness *h, int n)
{
    uint8_t data[8];
    for (int k = 0; k < n; k++) {
        if (h->feedback_on) {
            model_feedback(&h->model, data);
            dji_parse_feedback(data, h->now_ms, &h->m.fb);
        }
        h->last_out = dji_update_control(&h->m, h->now_ms, 0.001f);
        for (int s = 0; s < 10; s++) {
            model_step(&h->model, h->last_out, 0.0001f);
        }
        h->now_ms++;
    }
}

// 角度の折り返しで多回転カウントが正しく数えられるか
static void test_wrap()
{
    struct dji_feedback fb;
    memset(&fb, 0, sizeof(fb));
    uint8_t d[8] = {0};
    int angles[5] = {8000, 8150, 100, 300, 8100};
    for (int i = 0; i < 5; i++) {
        d[0] = angles[i] >> 8;
        d[1] = angles[i] & 0xFF;
        dji_parse_feedback(d, i, &fb);
    }
    char buf[96];
    snprintf(buf, sizeof(buf), "count=%lld (expect 8000->8150->100->300->8100 = +150+142+200-392 = 100)", (long long)fb.count);
    check("wraparound", fb.count == 100, buf);
}

// 電流指令が上位バイト先で詰められるか
static void test_pack()
{
    int16_t c[4] = {1000, -1000, 16384, -1};
    uint8_t d[8];
    dji_pack_currents(c, d);
    int ok = d[0] == 0x03 && d[1] == 0xE8 && d[2] == 0xFC && d[3] == 0x18 && d[4] == 0x40 && d[5] == 0x00 && d[6] == 0xFF && d[7] == 0xFF;
    check("pack currents (big endian)", ok, "");
}

// 速度1.0rpsへのステップ応答
static void test_speed(int type, const char *name)
{
    struct harness h;
    setup_h(&h, type);
    step_ms(&h, 50);
    dji_set_mode(velocity_mode, &h.m);
    dji_set_vel(1.0f, &h.m);
    int settle = -1;
    for (int t = 0; t < 1500; t++) {
        step_ms(&h, 1);
        float v = dji_calc_vel_rps(&h.m);
        if (settle < 0 && fabsf(v - 1.0f) < 0.02f) {
            settle = t;
        }
        if (settle >= 0 && fabsf(v - 1.0f) >= 0.05f && t < settle + 50) {
            settle = -1;
        }
    }
    float v_end = 0.0f;
    for (int t = 0; t < 100; t++) {
        step_ms(&h, 1);
        v_end += dji_calc_vel_rps(&h.m) / 100.0f;
    }
    char buf[128];
    snprintf(buf, sizeof(buf), "settle(2%%)=%d ms, mean vel=%.4f rps", settle, v_end);
    check(name, settle >= 0 && settle < 500 && fabsf(v_end - 1.0f) < 0.01f, buf);
}

// 速度制御中に負荷トルクを加えたときの回復
static void test_speed_load()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(velocity_mode, &h.m);
    dji_set_vel(1.0f, &h.m);
    step_ms(&h, 800);
    h.model.load_torque_out = 2.0f;
    float v_min = 10.0f;
    for (int t = 0; t < 300; t++) {
        step_ms(&h, 1);
        float v = dji_calc_vel_rps(&h.m);
        if (v < v_min) {
            v_min = v;
        }
    }
    step_ms(&h, 700);
    float v_end = dji_calc_vel_rps(&h.m);
    char buf[128];
    snprintf(buf, sizeof(buf), "2Nm load: dip to %.3f rps, after 1s %.3f rps, current=%d", v_min, v_end, h.last_out);
    check("speed M3508 with load step", fabsf(v_end - 1.0f) < 0.03f, buf);
}

// 台形プロファイル付きの位置制御
static void test_position_profile()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_profile_vel(360.0f, &h.m);
    dji_set_profile_accel(720.0f, &h.m);
    dji_set_mode(encoder_position_mode, &h.m);
    step_ms(&h, 20);
    dji_set_pos(1000.0f, &h.m);
    float max_pos = -1e9f;
    int reach = -1;
    float max_track = 0.0f;
    for (int t = 0; t < 5000; t++) {
        step_ms(&h, 1);
        float p = dji_calc_pos_deg(&h.m);
        if (p > max_pos) {
            max_pos = p;
        }
        float track = fabsf(h.m.smooth_target - p);
        if (track > max_track) {
            max_track = track;
        }
        if (reach < 0 && fabsf(p - 1000.0f) < 1.0f) {
            reach = t;
        }
    }
    float p_end = dji_calc_pos_deg(&h.m);
    float true_out = (h.model.theta - 0.3f) / (2.0f * M_PI) * 360.0f / h.model.gear;
    char buf[200];
    snprintf(buf, sizeof(buf), "reach(±1deg)=%d ms, overshoot=%.2f deg, max tracking err=%.2f deg, final=%.3f deg (model %.3f)",
             reach, max_pos - 1000.0f, max_track, p_end, true_out);
    check("position M3508 profile 360deg/s 720deg/s2 -> 1000deg", reach > 3000 && reach < 4200 && fabsf(p_end - 1000.0f) < 0.5f && max_pos - 1000.0f < 2.0f, buf);
}

// プロファイルなしの位置ステップ
static void test_position_step()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(encoder_position_mode, &h.m);
    step_ms(&h, 20);
    dji_set_pos(90.0f, &h.m);
    float max_pos = -1e9f;
    for (int t = 0; t < 2000; t++) {
        step_ms(&h, 1);
        float p = dji_calc_pos_deg(&h.m);
        if (p > max_pos) {
            max_pos = p;
        }
    }
    float p_end = dji_calc_pos_deg(&h.m);
    char buf[128];
    snprintf(buf, sizeof(buf), "no profile: overshoot=%.2f deg, final=%.3f deg", max_pos - 90.0f, p_end);
    check("position M3508 step 90deg (no profile)", fabsf(p_end - 90.0f) < 0.5f && max_pos - 90.0f < 10.0f, buf);
}

// 回転方向の反転
static void test_rot_dir()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_rot_dir(1, &h.m);
    dji_set_mode(velocity_mode, &h.m);
    dji_set_vel(1.0f, &h.m);
    step_ms(&h, 1000);
    float v = dji_calc_vel_rps(&h.m);
    float rotor_rps = h.model.omega / (2.0f * M_PI);
    char buf[128];
    snprintf(buf, sizeof(buf), "reported %.3f rps, rotor %.1f rps (should be negative)", v, rotor_rps);
    check("rot_dir=1 reverses motor", fabsf(v - 1.0f) < 0.02f && rotor_rps < 0.0f, buf);
}

// フィードバックが100ms途切れたときの停止と復帰
static void test_offline()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(velocity_mode, &h.m);
    dji_set_vel(1.0f, &h.m);
    step_ms(&h, 500);
    h.feedback_on = 0;
    step_ms(&h, 99);
    int16_t out_99 = h.last_out;
    int online_99 = h.m.online;
    step_ms(&h, 2);
    int16_t out_101 = h.last_out;
    int online_101 = h.m.online;
    h.feedback_on = 1;
    step_ms(&h, 800);
    float v = dji_calc_vel_rps(&h.m);
    char buf[160];
    snprintf(buf, sizeof(buf), "99ms: online=%d out=%d / 101ms: online=%d out=%d / resumed vel=%.3f", online_99, out_99, online_101, out_101, v);
    check("offline after 100ms, resume", online_99 == 1 && online_101 == 0 && out_101 == 0 && fabsf(v - 1.0f) < 0.02f, buf);
}

// 停止モードで原点と目標値がリセットされるか
static void test_stop_origin()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(velocity_mode, &h.m);
    dji_set_vel(1.0f, &h.m);
    step_ms(&h, 500);
    float before = dji_calc_pos_deg(&h.m);
    dji_set_mode(stop_mode, &h.m);
    step_ms(&h, 5);
    float after = dji_calc_pos_deg(&h.m);
    char buf[128];
    snprintf(buf, sizeof(buf), "pos before stop=%.1f deg, during stop=%.2f deg, out=%d, goal_vel=%.1f", before, after, h.last_out, h.m.goal_vel);
    check("stop resets origin and goals", before > 50.0f && fabsf(after) < 1.0f && h.last_out == 0 && h.m.goal_vel == 0.0f, buf);
}

// 電流直接指令と上限
static void test_direct_current()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(pwm_mode, &h.m);
    dji_set_current(3000, &h.m);
    step_ms(&h, 2);
    int16_t a = h.last_out;
    dji_set_current(20000, &h.m);
    step_ms(&h, 2);
    int16_t b = h.last_out;
    char buf[96];
    snprintf(buf, sizeof(buf), "3000 -> %d, 20000 -> %d (clamped to 16384)", a, b);
    check("direct current mode", a == 3000 && b == 16384, buf);
}

// PCからの制御テーブルのフレーム処理
static void test_table()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    struct dji_motor dummy;
    dji_init_motor(2, DJI_M3508, &dummy);
    struct dji_motor *motors[4] = {&dummy, &h.m, NULL, NULL};
    uint32_t rid = 0;
    int32_t rval = 0;
    uint8_t f_mode[2] = {OPERATING_MODE_ADDR, velocity_mode};
    uint8_t f_vel[5] = {GOAL_VEL_ADDR, 0xDC, 0x05, 0x00, 0x00};
    uint8_t f_neg[5] = {GOAL_POS_ADDR, 0x18, 0xFC, 0xFF, 0xFF};
    uint8_t f_gain[5] = {VEL_P_ADDR, 0x10, 0x27, 0x00, 0x00};
    int r1 = dji_handle_pc_frame(0x011, f_mode, 2, motors, &rid, &rval);
    int r2 = dji_handle_pc_frame(0x011, f_vel, 5, motors, &rid, &rval);
    dji_handle_pc_frame(0x011, f_neg, 5, motors, &rid, &rval);
    dji_handle_pc_frame(0x011, f_gain, 5, motors, &rid, &rval);
    int r_none = dji_handle_pc_frame(0x012, f_vel, 5, motors, &rid, &rval);
    step_ms(&h, 1000);
    uint8_t f_read[1] = {CURRENT_SPEED_ADDR};
    int r3 = dji_handle_pc_frame(0x011, f_read, 1, motors, &rid, &rval);
    char buf[200];
    snprintf(buf, sizeof(buf), "mode=%d goal_vel=%.3f goal_pos=%.3f vel_kp=%.2f, reply id=0x%03X val=%d, motor2 ignored=%d",
             h.m.mode, h.m.goal_vel, h.m.goal_pos, h.m.vel_pid.kp, rid, rval, r_none == 0);
    int ok = r1 == 0 && r2 == 0 && h.m.mode == velocity_mode && fabsf(h.m.goal_vel - 1.5f) < 1e-6f && fabsf(h.m.goal_pos + 1.0f) < 1e-6f &&
             fabsf(h.m.vel_pid.kp - 10.0f) < 1e-6f && r3 == 1 && rid == 0x015 && rval > 1450 && rval < 1550;
    check("control table frames (same format as DC version)", ok, buf);
}

// 電流指令で範囲の端を越えると外向きの電流が0になり、内向きの電流は通るか(回転方向が逆でも同じ)。惰性で進んだ量も表示する
static void test_limit_current(int rot_dir)
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_rot_dir(rot_dir, &h.m);
    dji_set_mode(pwm_mode, &h.m);
    step_ms(&h, 5);
    dji_set_limit_min(-90.0f, &h.m);
    dji_set_limit_max(90.0f, &h.m);
    dji_set_current(800, &h.m);
    int t = 0;
    while (dji_calc_pos_deg(&h.m) < 90.0f && t < 5000) {
        step_ms(&h, 1);
        t++;
    }
    step_ms(&h, 2);
    int16_t out_outward = h.last_out;
    float coast_start = dji_calc_pos_deg(&h.m);
    step_ms(&h, 200);
    float coast = dji_calc_pos_deg(&h.m) - coast_start;
    dji_set_current(-800, &h.m);
    step_ms(&h, 2);
    int16_t out_inward = h.last_out;
    int16_t expect_inward = -800;
    if (rot_dir == 1) {
        expect_inward = 800;
    }
    char buf[200];
    snprintf(buf, sizeof(buf), "rot_dir=%d: reached 90 at %d ms, outward out=%d, inward out=%d, coast in 200 ms after cut=%.1f deg",
             rot_dir, t, out_outward, out_inward, coast);
    char name[64];
    snprintf(name, sizeof(name), "range limit cuts outward current (rot_dir=%d)", rot_dir);
    check(name, t < 5000 && out_outward == 0 && out_inward == expect_inward, buf);
}

// 位置制御で範囲の外を目標にしても、目標が範囲の端に収められるか
static void test_limit_position()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    step_ms(&h, 50);
    dji_set_mode(encoder_position_mode, &h.m);
    step_ms(&h, 5);
    dji_set_limit_min(-50.0f, &h.m);
    dji_set_limit_max(100.0f, &h.m);
    dji_set_pos(200.0f, &h.m);
    float max_pos = -1e9f;
    for (int t = 0; t < 2000; t++) {
        step_ms(&h, 1);
        float p = dji_calc_pos_deg(&h.m);
        if (p > max_pos) {
            max_pos = p;
        }
    }
    float p_end = dji_calc_pos_deg(&h.m);
    char buf[128];
    snprintf(buf, sizeof(buf), "goal 200 in [-50,100]: final=%.2f deg, max=%.2f deg", p_end, max_pos);
    check("range limit clamps position goal", fabsf(p_end - 100.0f) < 1.0f && max_pos < 110.0f, buf);
}

// 停止すると原点が変わるので、範囲制限が解除されるか。アドレス21・22で設定できるか
static void test_limit_table_and_stop()
{
    struct harness h;
    setup_h(&h, DJI_M3508);
    struct dji_motor *motors[4] = {&h.m, NULL, NULL, NULL};
    uint32_t rid = 0;
    int32_t rval = 0;
    uint8_t f_min[5] = {ENC_LIMIT_MIN_ADDR, 0x60, 0x79, 0xFE, 0xFF};
    uint8_t f_max[5] = {ENC_LIMIT_MAX_ADDR, 0xA0, 0x86, 0x01, 0x00};
    uint8_t f_mode[2] = {OPERATING_MODE_ADDR, pwm_mode};
    uint8_t f_stop[2] = {OPERATING_MODE_ADDR, stop_mode};
    step_ms(&h, 50);
    dji_handle_pc_frame(0x010, f_mode, 2, motors, &rid, &rval);
    dji_handle_pc_frame(0x010, f_min, 5, motors, &rid, &rval);
    dji_handle_pc_frame(0x010, f_max, 5, motors, &rid, &rval);
    step_ms(&h, 5);
    float min_set = h.m.limit_min;
    float max_set = h.m.limit_max;
    dji_handle_pc_frame(0x010, f_stop, 2, motors, &rid, &rval);
    step_ms(&h, 2);
    char buf[128];
    snprintf(buf, sizeof(buf), "set [%.1f, %.1f], after stop [%.1f, %.1f]", min_set, max_set, h.m.limit_min, h.m.limit_max);
    check("range limit via table, cleared by stop", fabsf(min_set + 100.0f) < 1e-3f && fabsf(max_set - 100.0f) < 1e-3f &&
          h.m.limit_min == 0.0f && h.m.limit_max == 0.0f, buf);
}

// 全テストを実行して失敗数を返す
int main()
{
    test_wrap();
    test_pack();
    test_speed(DJI_M3508, "speed M3508 step 1.0 rps");
    test_speed(DJI_M2006, "speed M2006 step 1.0 rps");
    test_speed_load();
    test_position_profile();
    test_position_step();
    test_rot_dir();
    test_offline();
    test_stop_origin();
    test_direct_current();
    test_table();
    test_limit_current(0);
    test_limit_current(1);
    test_limit_position();
    test_limit_table_and_stop();
    printf("failures: %d\n", failures);
    return failures;
}
