#include <Arduino.h>
#include <ah_potentio_esp32.h>

// GPIO番号から、ADC1のチャンネルを求める
static adc1_channel_t pin_to_channel(int pin)
{
    return (adc1_channel_t)digitalPinToAnalogChannel(pin);
}

// ADC1を12bitにし、ポテンショをつないだGPIOのチャンネルを11dB減衰に設定する
void init_potentio(int pin)
{
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(pin_to_channel(pin), ADC_ATTEN_DB_11);
}

// ADC値(0〜4095)を角度(0〜3600deg)に換算する
float calc_degree_from_potentio(int potentio_value)
{
    float degree = float(potentio_value * 3600 / 4096.000);
    return degree;
}

// ポテンショをつないだGPIOのADCを64回読み、最大値と最小値を除いた平均を角度に換算して返す
float read_potentio(int pin)
{
    long sum = 0;
    int min_val = 4096;
    int max_val = 0;
    int potentio_value = 0;

    for (int i = 0; i < 64; i++) {
        potentio_value = adc1_get_raw(pin_to_channel(pin));
        sum += potentio_value;

        if (potentio_value < min_val) {
            min_val = potentio_value;
        }

        if (potentio_value > max_val) {
            max_val = potentio_value;
        }
    }

    sum -= min_val;
    sum -= max_val;

    int filtered_potentio_value = sum / (64 - 2);

    float degree = calc_degree_from_potentio(filtered_potentio_value);

    return degree;
}
