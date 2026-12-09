#include "ah_encoder_esp32.h"

// カウント差分と経過時間から回転速度[rps]を計算する
static float calc_rpm_from_countdiff(int16_t now_count, int16_t pre_count, int enc_resolution, float dt)
{
    int delta_count = now_count - pre_count;
    float delta_count_f = (float)delta_count;
    float diff_count_sec = (delta_count_f / dt);
    float vel = (diff_count_sec / (float)enc_resolution);

    return vel;
}

// カウント差分を角度変化[deg]に換算する
static float calc_diffdegree(int16_t now_count, int16_t pre_count, int enc_resolution)
{

    int delta_count = now_count - pre_count;
    float delta_count_f = (float)delta_count;

    float diff_degree = (delta_count_f / enc_resolution) * 360.00;

    return diff_degree;
}

// 前回からの経過時間[s]を計算する(初回と0のときは0.01s)
static float calc_dt(unsigned int now_time, unsigned int pre_time)
{
    float dt = (now_time - pre_time) / 1000.000f;

    if (dt == 0.0f || pre_time == 0) {
        return 0.010f;
    } else {
        return dt;
    }
}

// パルスカウンタを読んで速度と積算角度を更新し、カウンタをクリアする
void update_enc(struct encoder *p)
{
    unsigned int now_time = millis();

    float dt = calc_dt(now_time, p->pre_time);
    pcnt_get_counter_value(p->PCNT_UNIT, &p->now_count);
    float vel = calc_rpm_from_countdiff(p->now_count, p->pre_count, p->enc_resolution, dt);
    float diffpos = calc_diffdegree(p->now_count, p->pre_count, p->enc_resolution);
    p->pre_time = now_time;
    p->pre_count = 0;
    pcnt_counter_clear(p->PCNT_UNIT);

    p->vel = vel;
    p->pos += diffpos;
}

// エンコーダーの状態とパルスカウンタを0に戻す
void reset_enc(encoder *p)
{
    p->pre_count = 0;
    p->now_count = 0;
    p->vel = 0.00;
    p->pos = 0.00;
    p->pre_time = 0;
    pcnt_counter_clear(p->PCNT_UNIT);
}

// PCNTユニットを選んでピンを設定し、1逓倍でエンコーダーを開始する
void init_enc(const int pcnt_unit_num, const int enc_pinnum_a, const int enc_pinnum_b, const int enc_resolution,
              encoder *p)
{
    p->enc_resolution = enc_resolution;
    p->enc_pinnum_a = enc_pinnum_a;
    p->enc_pinnum_b = enc_pinnum_b;

    if (pcnt_unit_num == 0) {
        p->PCNT_UNIT = PCNT_UNIT_0;
    } else if (pcnt_unit_num == 1) {
        p->PCNT_UNIT = PCNT_UNIT_1;
    } else if (pcnt_unit_num == 2) {
        p->PCNT_UNIT = PCNT_UNIT_2;
    } else if (pcnt_unit_num == 3) {
        p->PCNT_UNIT = PCNT_UNIT_3;
    }
    reset_enc(p);

    pinMode(enc_pinnum_a, INPUT_PULLUP);
    pinMode(enc_pinnum_b, INPUT_PULLUP);

    qei_setup_x1(p->PCNT_UNIT, enc_pinnum_a, enc_pinnum_b);
}
