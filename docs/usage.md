# 使い方ガイド

このリポジトリのライブラリを、**自分のコードからどう使うか** をまとめます。
ライブラリの中で何をしているか(処理の流れ、数式、通信の形式)は、`docs/spec/` の仕様書にあります。

| 文書 | 内容 |
|---|---|
| `README.md` | 全体の構成、共通の約束ごと、送り方の方針、セットアップ |
| `docs/usage.md`(この文書) | 各ライブラリの使い方と、使用例 |
| `docs/spec/*.md` | 各ライブラリの中身の仕様 |

---

## 0. やりたいことから探す

| やりたいこと | 使うもの | 節 |
|---|---|---|
| DCモーターをCANで動かせるESP32を作る | `firmware/apps/dc_motor_ctrl` | 1.1 |
| PIDゲインと前送りを、自動で求めて設定する | `tools/pid_tuner` | 3.1 |
| DJIモーター(M3508・M2006)を動かせるESP32を作る | `firmware/apps/robomaster_ctrl`(`ah_dji_motor`) | 1.2 |
| IMUと計測輪の値をPCに送るESP32-S3を作る | `firmware/apps/feedback_s3` | 1.3 |
| CANを使わず、ESP32単体でモーターをPID制御する | `ah_encoder_esp32`、`ah_motor_driver`、`ah_pid_controller` | 1.4 |
| 有線LAN(W5500)でESP32に指令を送る | `esp32_w5500`、`ah_python_ether.py` | 1.5、2.5 |
| PCのPythonからCANでモーターを動かす | `ah_python_can.py` | 2.1 |
| ROS 2のノード(足回り・Action Server)からCANで動かす | `ah_python_can.py` + 定期送信 | 2.2 |
| ROS 2からDynamixelを動かす | `dyna_handler_sync_node` + `DynaTarget` | 2.3 |
| ROS 2を使わずにDynamixelを動かす | `dyna_lib.py` | 2.3 |
| IMUと計測輪の値をPCで受け取る | `recv_feedback.py` | 2.4 |
| モーターのゲインを手で調整する | `tools/can_gui` | 3 |
| 新しい機構を追加する | – | 4 |
| うまく動かない | – | 5 |

---

## 1. ESP32側

### 1.1 DCモーター4個をCANで動かす(`firmware/apps/dc_motor_ctrl`)

**全体の流れ**

1. `src/main.cpp` で、ボードのCAN IDとモーターの設定を決める
2. 必要なら、ピン配置(`firmware/lib/ah_pid_esp/ah_pid_esp.cpp`)を基板に合わせる
3. PlatformIOでビルド・書き込み
4. GUI(3章)でゲインを調整する
5. PC側(2.1、2.2)から指令を送る

**`src/main.cpp`**

```cpp
#include <Arduino.h>
#include <WiFi.h>
#include <ah_esp32_can.h>
#include <ah_pid_esp.h>

const int ESP32_ID = 0x050;

const int MOTOR_COUNT = 4;
const int MAX_OUTPUT_PWM = 1000;
const int MAX_I_VALUE = 1000;
const int ENC_RESOLUTION = 2048;
const int PID_PERIOD_MS = 10;

const struct motor_config MOTOR_CONFIG[MOTOR_COUNT] = {
    {.driver = DRIVER_CYTRON, .pwm_a = 32, .pwm_b = 33, .enc_a = 23, .enc_b = 19, .potentio = 35, .air = 33},
    {.driver = DRIVER_CYTRON, .pwm_a = 26, .pwm_b = 25, .enc_a = 18, .enc_b = 17, .potentio = 34, .air = 25},
    {.driver = DRIVER_CYTRON, .pwm_a = 27, .pwm_b = 14, .enc_a = 16, .enc_b = 21, .potentio = 36, .air = 14},
    {.driver = DRIVER_CYTRON, .pwm_a = 12, .pwm_b = 13, .enc_a = 2, .enc_b = 15, .potentio = 37, .air = 13},
};

void disable_wifi()
{
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    btStop();
}

motor_controller motor[MOTOR_COUNT];

void setup()
{
    Serial.begin(921600);
    disable_wifi();

    for (int i = 0; i < MOTOR_COUNT; i++) {
        init_motor_controller(MAX_OUTPUT_PWM, MAX_I_VALUE, ENC_RESOLUTION, PID_PERIOD_MS, i, &MOTOR_CONFIG[i], &motor[i]);
    }

    init_can(ESP32_ID, motor);
}

void loop()
{
    vTaskDelete(NULL);
}
```

**変えるところ**

| 項目 | 場所 | 決め方 |
|---|---|---|
| `ESP32_ID` | `main.cpp` | ボードごとに別の値。**0x10の倍数**(0x010、0x020、…)。モーター0〜3のCAN IDは `ESP32_ID + 0`〜`+3` になる |
| `MAX_OUTPUT_PWM` | `main.cpp` | PID出力の上限(PWM、最大1023) |
| `MAX_I_VALUE` | `main.cpp` | 位置PIDのI項の上限(PWMと同じ単位) |
| `ENC_RESOLUTION` | `main.cpp` | エンコーダーの1回転あたりのパルス数(1逓倍) |
| `PID_PERIOD_MS` | `main.cpp` | PID周期[ms]。通常は10 |
| `MOTOR_CONFIG` | `main.cpp` | モーターごとのドライバの種類とピン(下の表)。**ピンやドライバを変えるときは、ここだけを変える(ライブラリは触らない)** |

| `MOTOR_CONFIG` の項目 | 意味 |
|---|---|
| `driver` | `DRIVER_CYTRON`(PWM + 方向)か `DRIVER_IBT2`(RPWM + LPWM)。モーターごとに選べるので、1枚のESP32で混在できる |
| `pwm_a`、`pwm_b` | Cytronなら PWM・DIR、IBT-2なら RPWM・LPWM のピン |
| `enc_a`、`enc_b` | エンコーダーのA相・B相 |
| `potentio` | ポテンショのピン(ADC1:GPIO32〜39)。使わないなら `-1` |
| `air` | エアの出力ピン。使わないなら `-1`。Cytronなら方向ピンと共用できる。IBT-2のモーターでは `-1` にする |

配列の何番目かが、モーター番号(0〜3)です。CAN IDは `ESP32_ID + モーター番号` で、PWMのチャンネルとパルスカウンタの番号も、ライブラリがモーター番号から決めます。

**CytronとIBT-2を混ぜる例**(モーター2・3をIBT-2にする)

```cpp
const struct motor_config MOTOR_CONFIG[MOTOR_COUNT] = {
    {.driver = DRIVER_CYTRON, .pwm_a = 32, .pwm_b = 33, .enc_a = 23, .enc_b = 19, .potentio = 35, .air = 33},
    {.driver = DRIVER_CYTRON, .pwm_a = 26, .pwm_b = 25, .enc_a = 18, .enc_b = 17, .potentio = 34, .air = 25},
    {.driver = DRIVER_IBT2, .pwm_a = 27, .pwm_b = 4, .enc_a = 16, .enc_b = 21, .potentio = 36, .air = -1},
    {.driver = DRIVER_IBT2, .pwm_a = 22, .pwm_b = 13, .enc_a = 2, .enc_b = 15, .potentio = 39, .air = -1},
};
```

| IBT-2を使うときの注意 | 理由 |
|---|---|
| R_EN・L_ENは電源(5 V)に直結する | ESP32からは制御しない前提 |
| RPWM・LPWMに10 kΩ程度のプルダウン抵抗を付ける(基板に付いていれば不要) | ESP32がピンを初期化するまでの間に、モーターが動かないようにする |
| GPIO12・GPIO14はIBT-2に使わない(上の例では別のピンに変えている) | 起動時の設定に使うピン(12)と、起動時に信号が出ることがあるピン(14)のため |
| ゲインはIBT-2のモーターで調整し直す | IBT-2はPWM 0でブレーキになるなど、止まり方や不感帯がCytronと違う |
| 動かない・不安定なら、信号のレベル変換を入れる | IBT-2の入力は5 V系のバッファのことが多く、3.3 VはHIGHの下限付近 |

上のIBT-2の例のピン(4、22、39)は、空いているピンの一例です。実際の基板の配線に合わせてください。

**書き込んだ後**

電源を入れた直後は、全モーターが停止モード・ゲイン0です。PCから「ゲイン → モード → 目標値」の順に送ると動きます(2.1)。

### 1.2 DJIモーターを動かす(`firmware/apps/robomaster_ctrl`)

M3508(C620)とM2006(C610)に対応しています(`ah_dji_motor`)。**PCからはDCモーター版とまったく同じ関数・単位で操作できます**(2.1、2.2がそのまま使える)。

**`src/main.cpp` の主な部分**

```cpp
const int ESP32_ID = 0x010;
const int DJI_TX_PIN = 5;
const int DJI_RX_PIN = 4;

const struct mcp2515_pins PC_CAN_PINS = {
    .cs = 17,
    .sck = 18,
    .miso = 19,
    .mosi = 23,
    .int_pin = 14,
    .reset = 12,
};

struct dji_motor motor_1;
struct dji_motor motor_2;
struct dji_motor motor_3;
struct dji_motor motor_4;

struct dji_motor *motors[DJI_PC_MOTOR_COUNT] = {&motor_1, &motor_2, &motor_3, &motor_4};

void setup()
{
    dji_init_motor(1, DJI_M3508, &motor_1);
    dji_init_motor(2, DJI_M3508, &motor_2);
    dji_init_motor(3, DJI_M3508, &motor_3);
    dji_init_motor(4, DJI_M3508, &motor_4);

    dji_bus_init(DJI_TX_PIN, DJI_RX_PIN);
    for (int i = 0; i < DJI_PC_MOTOR_COUNT; i++) {
        dji_bus_add_motor(motors[i]);
    }
    init_can(ESP32_ID, &PC_CAN_PINS, motors);
}
```

**変えるところ**

| 項目 | 決め方 |
|---|---|
| `dji_init_motor` の第1引数 | ESC(C620/C610)に設定したID(1〜8) |
| 第2引数 | `DJI_M3508` または `DJI_M2006` |
| `motors[]` の並び順 | PCから見たモーター番号0〜3の順。`motors[0]` がCAN ID `ESP32_ID + 0` に対応する |
| `ESP32_ID` | DCモーター版と同じく、0x10の倍数で、他のボードと重ならない値 |
| `DJI_TX_PIN`、`DJI_RX_PIN` | DJIモーター側のCANトランシーバーにつないだピン |
| `PC_CAN_PINS` | PC側のMCP2515につないだピン。ピンの設定はすべて `main.cpp` にあり、ライブラリを書き換える必要はない |

`init_can` が0以外を返したときは、MCP2515との通信に失敗しています(1:リセットできない → SPIの配線・CS・電源を確認)。番号の意味は `docs/spec/ah_can_libraries_for_esp32.md` にあります。

**PCから見たときのDCモーター版との違い**

| 項目 | DJI版での扱い |
|---|---|
| 位置制御 | エンコーダー位置制御(モード1)を使う。ポテンショ位置制御(モード2)とエア(モード5)は停止と同じ |
| PWMモード(モード4) | 電流の直接指令になる。`set_current_mode` と `set_goal_current` で送る(中身は `set_pwm_mode`、`set_goal_pwm` と同じ)。値はESCの電流指令(M3508:±16384 = ±20 A、M2006:±10000 = ±10 A) |
| 停止モード | 電流を0にするだけなので惰性で回る。その場で止めたいときは速度モードで目標0 |
| ゲインの単位 | 位置PIDは「偏差[deg] → 速度[deg/s]」、速度PIDは「偏差[ローターrpm] → 電流」。DCモーター版と同じ数字は使えない |
| 既定のゲイン | 電源投入時から、位置PID Kp = 10、速度PID Kp = 8・Ki = 300 が入っている(シミュレーションで決めた初期値) |
| 回転方向 | 電流の向きと、角度・速度の符号を両方反転する(正の方向がそのまま逆になる) |
| フィードバックが途切れたとき | 100 msで電流を0にし、戻ったら制御を再開する |

最初に動かすときは、モーターを機構から外した状態で、速度制御(小さい速度)→ 位置制御の順に確かめ、GUIでゲインを調整してください。詳しくは `docs/spec/ah_dji_motor.md` を見てください。

**DJIモーターだけを、CANを使わずにESP32から直接動かす場合**

```cpp
#include <Arduino.h>
#include <ah_dji_bus.h>
#include <ah_dji_motor.h>
#include <operating_mode.h>

struct dji_motor motor_1;

void setup()
{
    dji_init_motor(1, DJI_M2006, &motor_1);
    dji_bus_init(5, 4);
    dji_bus_add_motor(&motor_1);
    dji_set_profile_vel(360.0, &motor_1);
    dji_set_profile_accel(720.0, &motor_1);
    dji_set_mode(encoder_position_mode, &motor_1);
}

void loop()
{
    dji_set_pos(90.0, &motor_1);
    delay(2000);
    dji_set_pos(0.0, &motor_1);
    delay(2000);
}
```

### 1.3 IMUと計測輪の値を送る(`firmware/apps/feedback_s3`)

`src/main.cpp` の中で、次の値を配線に合わせます。

| 項目 | コードの場所 | 今の値 |
|---|---|---|
| I2Cのピン | `Wire.begin(18, 17)` | SDA = GPIO18、SCL = GPIO17 |
| I2Cマルチプレクサのチャンネル | `select_i2c_channel(1)` | 1 |
| BNO055のアドレス | `0x29` | ADRピンを3.3Vにした場合 |
| 計測輪Xのエンコーダー | `init_enc(0, 9, 10, 2048, &enc_x)` | A相 GPIO9、B相 GPIO10、2048パルス/回転 |
| 計測輪Yのエンコーダー | `init_enc(1, 6, 7, 2048, &enc_y)` | A相 GPIO6、B相 GPIO7 |
| 送信周期 | `send_period` | 10 ms |

書き込むと、電源投入から約1秒後に、42バイトのパケットを100 Hzで送り始めます。受け取り方は2.4を見てください。

### 1.4 ライブラリを単体で使う(CANを使わない場合)

エンコーダー、モータードライバー、PID計算は、それぞれ単独でも使えます。ESP32単体で、1個のモーターを位置制御する例です。

```cpp
#include <Arduino.h>
#include <ah_encoder_esp32.h>
#include <ah_motor_driver.h>
#include <ah_pid_controller.h>

const int PIN_PWM = 32;
const int PIN_DIR = 33;
const int PIN_ENC_A = 23;
const int PIN_ENC_B = 19;
const int ENC_RESOLUTION = 2048;
const int PERIOD_MS = 10;
const float GOAL_DEG = 360.0;

encoder enc;
motor_driver driver;
pos_pid_controller pid;

void setup()
{
    init_enc(0, PIN_ENC_A, PIN_ENC_B, ENC_RESOLUTION, &enc);
    init_motor(DRIVER_CYTRON, PIN_PWM, PIN_DIR, 0, &driver);
    init_pos_pid(5.0, 0.0, 0.1, 1000, 500, &pid);
    pid.max_vel = 360.0;
    pid.max_acc = 720.0;
}

void loop()
{
    float dt = PERIOD_MS / 1000.0;
    update_enc(&enc);
    update_profile_vel(GOAL_DEG, dt, &pid);
    int pwm = calc_pos_pid(pid.current_smooth_target, enc.pos, dt, &pid);
    write_to_motor(pwm, &driver);
    delay(PERIOD_MS);
}
```

| 関数 | 使い方 |
|---|---|
| `init_enc(ユニット, A相, B相, 分解能, &enc)` | パルスカウンタのユニット(0〜3)を、モーターごとに別にする |
| `update_enc(&enc)` | 一定周期(50 ms以内)で呼ぶ。`enc.pos`[deg]、`enc.vel`[rps]が更新される |
| `init_motor(種類, ピンA, ピンB, チャンネル, &driver)` | 種類は `DRIVER_CYTRON`(ピンA=PWM、B=方向)か `DRIVER_IBT2`(A=RPWM、B=LPWM)。LEDCのチャンネル(0〜7)をモーターごとに別にする(IBT-2はチャンネル+8も使う) |
| `write_to_motor(pwm, &driver)` | 符号付きのPWM(−1023〜1023)。負なら逆回転 |
| `init_pos_pid(kp, ki, kd, 出力上限, I項上限, &pid)` | プロファイル(`max_vel`、`max_acc`)は、構造体のメンバに直接入れる |
| `update_profile_vel(目標, dt, &pid)` | 台形プロファイルを1周期進め、`pid.current_smooth_target` を更新する |
| `calc_pos_pid(目標, 現在値, dt, &pid)` | 位置型PIDの出力(PWM)を返す |
| `init_vel_pid` / `calc_vel_pid` | 速度型PID。目標と現在値は[rps] |

### 1.5 有線LANで指令を受ける(`esp32_w5500`)

このライブラリは、受信・送信の部分だけが実装されています。受け取った値をモーターに渡す部分は、使う側で書きます。CAN版と同じ「1000倍した値」の約束にした場合の例です。

```cpp
#include <Arduino.h>
#include <ah_control_table.h>
#include <ah_pid_esp.h>
#include <esp32_w5500.h>

const int ESP32_ID = 10;

const struct motor_config MOTOR_CONFIG[4] = {
    {.driver = DRIVER_CYTRON, .pwm_a = 32, .pwm_b = 33, .enc_a = 23, .enc_b = 19, .potentio = 35, .air = 33},
    {.driver = DRIVER_CYTRON, .pwm_a = 26, .pwm_b = 25, .enc_a = 18, .enc_b = 17, .potentio = 34, .air = 25},
    {.driver = DRIVER_CYTRON, .pwm_a = 27, .pwm_b = 14, .enc_a = 16, .enc_b = 21, .potentio = 36, .air = 14},
    {.driver = DRIVER_CYTRON, .pwm_a = 12, .pwm_b = 13, .enc_a = 2, .enc_b = 15, .potentio = 37, .air = 13},
};

motor_controller motor[4];
EthernetUDP udp;
RxPacket rx;

// 受け取った1パケットを、アドレスに応じて共有変数に書き込む
void apply_packet(RxPacket *packet)
{
    if (packet->motor_id > 3) {
        return;
    }
    motor_controller *ctrl = &motor[packet->motor_id];
    float value = (int32_t)packet->target / 1000.0;
    if (packet->table_addr == OPERATING_MODE_ADDR) {
        set_mode(packet->target, ctrl);
    } else if (packet->table_addr == GOAL_POS_ADDR) {
        set_pos(value, ctrl);
    } else if (packet->table_addr == GOAL_VEL_ADDR) {
        set_vel(value, ctrl);
    }
}

void setup()
{
    Serial.begin(115200);
    for (int i = 0; i < 4; i++) {
        init_motor_controller(1000, 1000, 2048, 10, i, &MOTOR_CONFIG[i], &motor[i]);
    }
    init_w5500(ESP32_ID, &udp);
}

void loop()
{
    if (receive_packet(&udp, &rx)) {
        apply_packet(&rx);
    }
    delay(1);
}
```

PC側の `udp_send` は `"<III"`(符号なし)で送るので、負の値はそのままでは送れません。負の目標値を使う場合は、Python側の形式を `"<IIi"` に変える必要があります。

---

## 2. PC側(Python・ROS 2)

### 2.1 PythonからCANでモーターを動かす(`ah_python_can.py`)

**準備**

```bash
./scripts/setup_can.sh
```

**速度制御の例**(モーター `0x051` を1.0 rpsで2秒回して止める)

```python
import time

import can

from ah_python_lib import ah_python_can as ahcan

CAN_CHANNEL = "can0"
MOTOR_ID = 0x051
VEL_GAIN = (20.0, 4000.0, 0.0)
GOAL_VEL = 1.0
RUN_SECONDS = 2.0
SEND_PERIOD = 0.02


def main():
    """ゲイン・モードを送ってから、目標速度を送り続けて最後に止める"""
    bus = can.Bus(interface="socketcan", channel=CAN_CHANNEL)
    ahcan.set_vel_pid_gain(MOTOR_ID, VEL_GAIN[0], VEL_GAIN[1], VEL_GAIN[2], bus)
    ahcan.set_enc_vel_mode(MOTOR_ID, bus)
    time.sleep(0.02)
    end = time.monotonic() + RUN_SECONDS
    while time.monotonic() < end:
        ahcan.set_goal_vel(MOTOR_ID, GOAL_VEL, bus)
        time.sleep(SEND_PERIOD)
    ahcan.set_stop_mode(MOTOR_ID, bus)
    bus.shutdown()


if __name__ == "__main__":
    main()
```

`VEL_GAIN` は、`tools/can_gui/can_test.py` に残っていた値です。モーターと負荷に合わせて、GUIで調整してください。

**位置制御の順番**

```python
ahcan.set_pos_pid_gain(MOTOR_ID, p_gain, i_gain, d_gain, bus)
ahcan.set_profile_vel(MOTOR_ID, 360.0, bus)
ahcan.set_profile_accel(MOTOR_ID, 720.0, bus)
ahcan.set_enc_pos_mode(MOTOR_ID, bus)
time.sleep(0.02)
ahcan.set_goal_pos(MOTOR_ID, 90.0, bus)
```

| 注意 | 理由 |
|---|---|
| モードを送ってから目標を送る | 停止モードの間は、目標値が毎周期0に戻される |
| エンコーダー位置制御の0度は「停止モードを抜けた位置」 | 停止モードでエンコーダーの角度が0にリセットされる |
| プロファイルを設定する | 設定しないと(0のまま)、目標位置へステップ状に一気に動く |

**関数の一覧**

| 種類 | 関数 | 値の単位 |
|---|---|---|
| モード | `set_stop_mode`、`set_enc_pos_mode`、`set_potentio_pos_mode`、`set_enc_vel_mode`、`set_pwm_mode`、`set_air_mode` | – |
| 目標値 | `set_goal_pos(id, deg, bus)`、`set_goal_vel(id, rps, bus)`、`set_goal_pwm(id, pwm, bus)`、`set_air(id, 0/1, bus)` | deg、rps、PWM |
| 設定 | `set_pos_pid_gain(id, p, i, d, bus)`、`set_vel_pid_gain(…)`、`set_profile_vel(id, deg/s, bus)`、`set_profile_accel(id, deg/s², bus)`、`set_motor_rot_dir(id, 0/1, bus)` | – |
| 読み出し | `read_pos(id, bus)`、`read_vel(id, bus)` → `(id, 値)`、失敗なら `(None, None)` | deg、rps |
| DJI用 | `set_current_mode(id, bus)`、`set_goal_current(id, 値, bus)` | ESCの電流指令値 |
| 前送り(DC版) | `set_ff_gain(id, 速度係数, 加速度係数, bus)` | PWM/rps、PWM/(rps/s)。値は `tools/pid_tuner` が求める。詳しくは `tools/pid_tuner/feedforward.md` |
| ポテンショの範囲制限(DC版) | `set_pot_limit(id, 最小角度, 最大角度, bus)`、`read_pot(id, bus)` | deg。2.1の「ポテンショで角度制御する機構」を参照 |
| エンコーダーの範囲制限(DC版・DJI版) | `set_enc_limit(id, 最小角度, 最大角度, bus)` | deg(停止した位置が0)。2.1の「エンコーダーの範囲制限」を参照 |

**送り直し**:CANは1回送るだけだと、ノイズなどでフレームが落ちたときに指令が届きません。`ahcan.start_resend(bus)` を最初に1回呼ぶと、それ以降の指令の最新値を覚えて、裏で送り直します(目標値は50 ms、設定は1秒ごと。新しい指令はその場で送るので遅れは増えない)。詳しくは README の4.4にあります。

```python
bus = can.Bus(interface="socketcan", channel="can0")
ahcan.start_resend(bus)
```

`read_pos`/`read_vel` は1 msしか返信を待たず、遅れて届いた古い返信を次の読み出しで拾うことがあります。読み出しを多用する場合は、GUIの `request_value` やゲイン調整ツールの `can_io.read_value`(要求の前に古い返信を捨て、IDが合う返信だけを待つ)の方式を参考にしてください。

**ポテンショで角度制御する機構(DC版)**

ポテンショメーターは、回せる範囲(10回転型なら3600°)の端を超えると壊れます。ファームウェアに範囲制限を設定すると、ポテンショの角度がその範囲の端に達したとき、**さらに進む向きの出力を0にします**(戻る向きは動かせます)。PWMモード・速度制御・位置制御のどのモードでも働きます。

```python
POT_LIMIT_MIN = 330.0    # ここで止める角度。壊れる角度より十分内側にする
POT_LIMIT_MAX = 3070.0

ahcan.set_pot_limit(MOTOR_ID, POT_LIMIT_MIN, POT_LIMIT_MAX, bus)
ahcan.set_stop_mode(MOTOR_ID, bus)
ahcan.set_pos_pid_gain(MOTOR_ID, p_gain, i_gain, d_gain, bus)
ahcan.set_profile_vel(MOTOR_ID, 360.0, bus)
ahcan.set_profile_accel(MOTOR_ID, 720.0, bus)
ahcan.set_potentio_pos_mode(MOTOR_ID, bus)
_, angle = ahcan.read_pot(MOTOR_ID, bus)
ahcan.set_goal_pos(MOTOR_ID, angle, bus)
```

| 注意 | 理由 |
|---|---|
| 範囲制限は、ゲインと同じく起動のたびに送る | ESP32は電源を切ると忘れる(初期値は「制限なし」) |
| 止める角度は、壊れる角度から余裕をとる | 出力を0にしてから止まるまでに、惰性で少し進む(シミュレーションでは約7°) |
| 正のPWMでポテンショの角度が増える向きにしておく | 逆向きだと、制限が進む向きではなく戻る向きを止めてしまう。`set_motor_rot_dir` で合わせる |
| 位置制御モードに入ってから目標を送るまでは、その場で止まっている | 停止モードの間は目標が0°に戻されるが、ファームウェアが「PCから目標が来るまでは今の角度を目標にする」ので動かない。目標は、送れるようになったらすぐ送ればよい |
| 目標角度は範囲制限の中に収められる | 範囲の外を目標に送っても、範囲の端で止まる |

**エンコーダーの範囲制限(DC版・DJI版)**

ポテンショがない機構でも、エンコーダー(DJIは内蔵エンコーダー)の角度で範囲制限をかけられます。働き方はポテンショの範囲制限と同じです(範囲の外へ向かう出力を0にする、目標角度は範囲に収める、どのモードでも働く)。ポテンショの範囲制限とは別に持っているので、使う・使わないをそれぞれ選べます(最小 < 最大なら有効、両方0なら無効)。

```python
ahcan.set_stop_mode(MOTOR_ID, bus)           # ここが0°になる
ahcan.set_enc_pos_mode(MOTOR_ID, bus)
ahcan.set_enc_limit(MOTOR_ID, -30.0, 1470.0, bus)  # 停止のあとに送る
```

| 注意 | 理由 |
|---|---|
| 停止のあとに送る | エンコーダーの角度は停止した位置が0になり、停止モードに入ると範囲制限は解除される(ずれた範囲が残らないようにするため) |
| 正の出力でエンコーダーの角度が増える向きにしておく(DC版) | 逆向きだと、制限が戻る向きを止めてしまう。`set_motor_rot_dir` で合わせる(DJI版は回転方向の設定が角度の符号にもかかるので、いつも合っている) |
| 止める角度は、壊れる角度から余裕をとる | DCはPWM 0でブレーキがかかるが、少し進む。DJIは電流0だと惰性で回り続けるので、余裕を大きめにとる |
| ポテンショで位置制御するモーターでは、ポテンショの範囲制限を使う | ポテンショ位置制御中は、ファームウェアの中でエンコーダーの角度がポテンショの角度で上書きされる |

### 2.2 ROS 2のノードからCANで動かす

ROS 2のノード(足回り、機構のAction Server)では、**1回だけ送らず、保存した値を定期的に送り直します**(`README.md` の4.4)。そのための小さなクラスの例です。

```python
from ah_python_lib import ah_python_can as ahcan

GOAL_PERIOD = 0.02
CONFIG_PERIOD = 1.0


class CanVelocityKeeper:

    def __init__(self, bus):
        """モーターごとの目標速度とゲインを保存する"""
        self.bus = bus
        self.goal_vel = {}
        self.vel_gain = {}

    def add_motor(self, can_id: int, p_gain: float, i_gain: float, d_gain: float):
        """速度制御するモーターを登録する"""
        self.goal_vel[can_id] = 0.0
        self.vel_gain[can_id] = (p_gain, i_gain, d_gain)

    def set_goal_vel(self, can_id: int, vel: float):
        """目標速度を保存し、すぐに1回送る"""
        self.goal_vel[can_id] = vel
        ahcan.set_goal_vel(can_id, vel, self.bus)

    def send_goals(self):
        """保存している目標速度を全モーターへ送る(GOAL_PERIODごとに呼ぶ)"""
        for can_id in self.goal_vel:
            ahcan.set_goal_vel(can_id, self.goal_vel[can_id], self.bus)

    def send_config(self):
        """ゲインと速度モードを全モーターへ送る(CONFIG_PERIODごとに呼ぶ)"""
        for can_id in self.vel_gain:
            gain = self.vel_gain[can_id]
            ahcan.set_vel_pid_gain(can_id, gain[0], gain[1], gain[2], self.bus)
            ahcan.set_enc_vel_mode(can_id, self.bus)
```

ノードへの組み込み方:

| 場所 | 呼ぶもの |
|---|---|
| `__init__` | `can.Bus(...)` を開き、`add_motor` で担当モーターを登録し、`send_config()` を1回呼ぶ |
| タイマー(`GOAL_PERIOD`) | `send_goals()` |
| タイマー(`CONFIG_PERIOD`) | `send_config()` |
| Action Serverの `execute_callback`、足回りのJoyコールバック | `set_goal_vel(can_id, 値)` |
| キャンセル・完了・入力が途切れたとき | `set_goal_vel(can_id, 0.0)`(保存値を0にする) |

Action Serverでは、コールバックの実行中もタイマーが動くように、`MultiThreadedExecutor` と `ReentrantCallbackGroup` を使います。
**1つのモーターには、1つのノードだけが送る** ようにしてください(複数のノードが同じモーターに送ると、交互に上書きされます)。

### 2.3 Dynamixelを動かす

**方法A:ROS 2のトピックで送る(おすすめ)**

1. `ros2/ah_ros2_dynamixel/config/dyna_params.yaml` に、使うIDとモードを書きます。

   ```yaml
   dyna_handler_node:
     ros__parameters:
       motor_ids: [1, 2]
       motors:
         id1:
           operating_mode: 3
           profile_vel: 50
           profile_accel: 50
         id2:
           operating_mode: 1
   ```

   | operating_mode | 意味 | 送るトピック |
   |---|---|---|
   | 1 | 速度制御 | `/dyna_target_vel` |
   | 3 | 位置制御(1回転以内) | `/dyna_target_pos` |
   | 4 | 拡張位置制御(多回転、起動時の位置が0) | `/dyna_target_extpos` |

2. Dynamixelノードを起動します。

   ```bash
   ros2 run ah_ros2_dynamixel dyna_handler_sync_node --ros-args \
     --params-file src/ah_robocon_libs/ah_ros2_dynamixel/config/dyna_params.yaml \
     -p port_name:=/dev/dynamixel
   ```

3. 自分のノードから `DynaTarget` を送ります。送り直しはDynamixelノードが行うので、目標が変わったときに1回送るだけで構いません。

   ```python
   from rclpy.node import Node

   from dyna_interfaces.msg import DynaTarget

   ARM_ID = 1


   class ArmNode(Node):

       def __init__(self):
           """Dynamixelの目標位置を送るパブリッシャーを作る"""
           super().__init__("arm_node")
           self.target_pub = self.create_publisher(DynaTarget, "/dyna_target_pos", 10)

       def move_to(self, position: int):
           """IDと目標位置を詰めて送る"""
           msg = DynaTarget()
           msg.id = ARM_ID
           msg.target = position
           self.target_pub.publish(msg)
   ```

   コマンドから試す場合:

   ```bash
   ros2 topic pub --once /dyna_target_pos dyna_interfaces/msg/DynaTarget "{id: 1, target: 2048}"
   ```

| 値の単位(Xシリーズ) | |
|---|---|
| 位置 | 1回転 = 4096(0〜4095) |
| 速度 | 1 = 0.229 rpm |

**方法B:ROS 2を使わずに `dyna_lib.py` を直接使う**

```python
import time

from ah_python_lib.dyna_lib import dxl_controller

PORT_NAME = "/dev/dynamixel"
DXL_ID = 1
POSITION_MODE = 3


def main():
    """位置制御で2点を往復させる"""
    dxl = dxl_controller(PORT_NAME, DXL_ID, POSITION_MODE)
    dxl.write_profile_vel(50)
    dxl.write_pos(1024)
    time.sleep(1.0)
    dxl.write_pos(3072)
    time.sleep(1.0)
    print("present position:", dxl.read_pos())
    dxl.set_torque(0)
    dxl.close_port()


if __name__ == "__main__":
    main()
```

`dxl_controller(ポート, ID, モード)` を作った時点で、トルクOFF → モード設定 → トルクONが行われます。ポートはすべてのインスタンスで共有されます。

### 2.4 IMUと計測輪の値を受け取る(`recv_feedback.py`)

```python
import math

import serial

from ah_python_lib.recv_feedback import receive_packet

SERIAL_PORT = "/dev/ttyACM0"
PACKET_FORMAT = "<BI9fB"
WHEEL_DIAMETER = 0.048


def calc_yaw(q_w: float, q_x: float, q_y: float, q_z: float):
    """クォータニオンからヨー角[rad]を計算する"""
    return math.atan2(2.0 * (q_w * q_z + q_x * q_y), 1.0 - 2.0 * (q_y * q_y + q_z * q_z))


def main():
    """パケットを受け取り、ヨー角と計測輪の速度[m/s]を表示する"""
    ser = serial.Serial(SERIAL_PORT, 115200, timeout=0.1)
    while True:
        packet = receive_packet(PACKET_FORMAT, ser)
        if packet is None:
            continue
        yaw = calc_yaw(packet[2], packet[3], packet[4], packet[5])
        vel_x = packet[9] * math.pi * WHEEL_DIAMETER
        vel_y = packet[10] * math.pi * WHEEL_DIAMETER
        print(f"t={packet[1]} yaw={yaw:.3f} vx={vel_x:.3f} vy={vel_y:.3f}")


if __name__ == "__main__":
    main()
```

| 添字 | 内容 | 単位 |
|---|---|---|
| 1 | ESP32の時刻 | ms |
| 2〜5 | クォータニオン w, x, y, z | – |
| 6〜8 | 角速度 x, y, z | rad/s |
| 9、10 | 計測輪X、Yの回転速度 | rps |

`WHEEL_DIAMETER`(計測輪の直径[m])と `SERIAL_PORT` は、実機に合わせて変えてください(ここに書いた値は例です)。USB CDCで接続する場合、ボーレートの値は通信速度に影響しません。

### 2.5 UDPで指令を送る(`ah_python_ether.py`)

```python
from ah_python_lib import ah_python_ether as ether

ESP32_ID = 10
MOTOR_ID = 0
GOAL_VEL_ADDR = 2


def main():
    """ESP32(192.168.10.10)のモーター0に、目標速度1.5rps(×1000)を送る"""
    sock = ether.init_udp()
    ether.udp_send(ESP32_ID, MOTOR_ID, GOAL_VEL_ADDR, 1500, sock)


if __name__ == "__main__":
    main()
```

PCのIPアドレスは、`192.168.10.x`(ESP32と同じネットワーク)に設定しておきます。ESP32側の受け取り方は1.5を見てください。

---

## 3. GUIでゲインを調整する(`tools/can_gui`)

```bash
pip3 install -r tools/can_gui/requirements.txt
PYTHONPATH=ros2/ah_python_lib_ros_pkg python3 tools/can_gui/can_gui.py
```

1. CAN IDを入れてEnter(例:`0x051`)
2. 回転方向を合わせる(PWMの正方向とエンコーダーの正方向を一致させる)
3. PIDゲインを入れて「適用」
4. DC版で前送りを使うなら係数を入れて「送る」、使わないなら「0にする」(ESP32に残った前送りも消える)
5. 位置制御なら、最大速度・最大加速度を入れる
6. モードを選び、トルクボタンを押す
7. 目標値をスピンボックスかスライダーで入れ、グラフ(破線が目標)を見ながらゲインを調整する
8. Escキーでいつでも停止

ゲイン調整ツールの結果を入れるときは、PIDゲインと前送りをセットで入れてください(前送りありで調整したゲインを、前送りなしで使うと、行き過ぎが増えます。`tools/pid_tuner/feedforward.md`)。

決まったゲインは、2.1や2.2の定数に書き写します(ESP32は電源を切るとゲインを忘れるため、PC側から毎回送ります)。詳しくは `docs/spec/can_gui_project.md` を見てください。

### 3.1 ゲインと前送りを自動で求めて設定する(`tools/pid_tuner`)

ゲインを手で探す代わりに、次をすべて自動で行います。

1. モーターにステップ状のPWM(DJIは電流)を入れて速度の応答を測り、モデル(むだ時間+一次遅れ)を同定する
2. 速度・位置のPIDゲインと、DC版の前送り(速度・加速度)を計算する
3. 応答の速さ(閉ループの時定数 λ)の候補を実機で試し、評価値(速さ・オーバーシュート・偏差)が一番良いものを選ぶ
4. 選んだゲインと前送りをモーターに送る

```bash
pip3 install -r tools/pid_tuner/requirements.txt
cd tools/pid_tuner
PYTHONPATH=../../ros2/ah_python_lib_ros_pkg python3 pid_tuner.py       # 設定値を書き換えて実行
PYTHONPATH=../../ros2/ah_python_lib_ros_pkg python3 pid_tuner_gui.py   # 画面から設定して実行
```

画面版は、設定・実行・中止(Esc)・試験中のグラフ・結果の表示とコード例のコピーができます(CAN調整GUIとは同時に起動しないでください)。

`pid_tuner.py` の先頭の定数を、モーターに合わせてから実行します(全体で30秒〜1分ほど)。

| モーター | `MOTOR_TYPE` | `STEP_BASE` | `STEP_AMPLITUDE` | `MAX_SAFE_VEL` |
|---|---|---|---|---|
| DCモーター | `"dc"` | 150(不感帯より上) | 250 | 機構が安全な速度 |
| M3508 | `"m3508"` | 0 | 1000 | 3.0 |
| M2006 | `"m2006"` | 0 | 600 | 3.0 |

結果は `pid_tuner_result/` に出ます。`summary.txt` に、選んだゲインと、PCから送るコード例が書かれています。ESP32は電源を切るとゲインを忘れるので、このコード例をROS 2のノードなどに書き写し、起動のたびに送ってください。

```
[選んだゲイン] 調整則: simc
  速度PID  P = 183.27, I = 6948.1, D = 0(狙いの時定数 15 ms)
  位置PID  P = 14.627, I = 72.276, D = 0.33554(狙いの時定数 30 ms)
  前送り   速度 = 201.49 PWM/rps, 加速度 = 5.3149 PWM/(rps/s)
[コード例] ESP32は電源を切ると忘れるので、起動のたびにPCから送る
  ahcan.set_vel_pid_gain(0x010, 183.27, 6948.1, 0, bus)
  ahcan.set_pos_pid_gain(0x010, 14.627, 72.276, 0.33554, bus)
  ahcan.set_ff_gain(0x010, 201.49, 5.3149, bus)
```

自動調整の好みは、次の定数で変えます。

| こうしたい | 変える定数 |
|---|---|
| オーバーシュートをもっと嫌う | `OVERSHOOT_WEIGHT` を大きく |
| 最後に残る偏差をもっと嫌う | `STEADY_WEIGHT` を大きく |
| もっと速い/穏やかな候補も試す | `VEL_LAMBDA_CANDIDATES`、`POS_LAMBDA_CANDIDATES` に小さい/大きい値を足す |
| 前送りを使わない | `USE_FEEDFORWARD = False` |
| 試さずに公式の値だけ出す | `AUTO_REFINE = False` |

**動ける範囲が限られた機構(アームなど)**

機構の範囲を超えると壊れるので、下限・上限を決め、調整のすべてをその中で行います。センサー(ポテンショ・エンコーダー)や制御方式(DC・DJI)に関係なく使えます。ポテンショは常にこの方法で調整します。

```python
POSITION_SENSOR = "encoder"  # ポテンショで角度制御するなら "potentio"
USE_RANGE = True             # エンコーダー・DJIで範囲を決める(ポテンショは常に)
RANGE_MIN = 0.0              # 絶対に超えてはいけない範囲[deg]
RANGE_MAX = 1500.0
STOP_MARGIN = 60.0           # 止まるまでの余裕
MAX_TEST_TRAVEL = 360.0      # 1回の試験で動かしてよい最大の角度
WAIT_HAND_MOVE = True        # 最初に、手で中央付近まで動かすのを待つ
MOVE_INPUT = 150.0           # DC:方向合わせと移動に使う小さいPWM(不感帯より上)
MOVE_VEL = 0.2               # DJI:方向合わせと移動に使う速度[rps]
```

| センサー | `RANGE_MIN`・`RANGE_MAX` の値 |
|---|---|
| ポテンショ | ポテンショの読み(絶対値)。GUIで、手でゆっくり端まで回して読みを確かめてから決める(0°・3600°の近くは使わない) |
| エンコーダー・DJI | ツールを起動した位置を0とした角度。**機構を下限に置いてから起動し、`RANGE_MIN = 0`、`RANGE_MAX = 動ける角度`** にする |

| 位置 | 意味 |
|---|---|
| `RANGE_MIN`〜`RANGE_MAX` | 絶対に超えてはいけない範囲 |
| そこから余裕の半分だけ内側 | ファームウェアの範囲制限。ここに達したら、ファームウェアが範囲の外へ向かう出力を0にする |
| そこから余裕だけ内側 | ツールが試験で動かす範囲 |

ツールは次の順に進みます。停止は最初の1回だけです(エンコーダーは停止すると位置が0に戻るため)。

1. 停止して、ここを0にする(ポテンショは読みのまま)。
2. モーターに力を入れない状態で今の位置を表示するので、**手で機構を範囲の中央付近まで動かして Enter** を押す。下限から上限の側へ動かしたのにエンコーダーの値が減ったときは、範囲を −`RANGE_MAX`〜−`RANGE_MIN` として扱います。端に近すぎると、動かす前に中止します。
3. **方向合わせ**:小さい入力で少し(8°)だけ動かし、正の入力でセンサーの値が増えるか確かめます。減るときは、DCモーターの回転方向を反転します(`summary.txt` に、運用でも `set_motor_rot_dir(id, 1)` を送るコード例が入ります)。
4. ファームウェアに範囲制限を送ります(ポテンショは1で送ります)。
5. 同定で動かす区間が範囲の中央に来る位置まで、小さい入力で自動で動かし、そこから正の向きに同定します。止めてから惰性で進んだ量が余裕の半分を超えたら、中止します。
6. 位置制御のまま、候補のゲインを入れ替えながら、範囲の中で向きを交互にして試験します(穏やかな候補から。範囲に近づいた候補が出たら、それより速い候補は試しません)。DJIは、範囲に収まるときだけ速度ループの試験もします。
7. 選んだゲインでもう一度確かめて、最後に停止します。

試験中は、ツールが位置を見張り、範囲や1回の移動量を超えそうになったら止めます。ツールが間に合わなくても、ファームウェアの範囲制限が止めます。ポテンショ位置制御は速度PIDを使わないので、速度ゲインは変更しません。`summary.txt` のコード例に、範囲制限を送る行も入ります。ポテンショの範囲制限(`set_pot_limit`)は、普段の運転でも起動のたびに必ず送ってください。エンコーダーの範囲制限(`set_enc_limit`)は、停止すると解除され、停止した位置が0になるので、運用で使うときは停止のあとにその位置に合わせて送ってください。

モーターは実際に回るので、機構は動いてもよい位置にしてください。最終的には、機構をつないだ状態で実行してください(負荷でゲインが変わるため)。手順・内部の動き・中止したときの対処は `tools/pid_tuner/README.md` に、式や判定のしかたは `docs/spec/pid_tuner.md` にあります。

---

## 4. 新しい機構を追加するときの手順

| 順 | やること | 参照 |
|---|---|---|
| 1 | モーターをどのESP32のどの番号(0〜3)につなぐか決める。空きがなければESP32を1枚足す | 1.1 |
| 2 | 新しいESP32なら、`ESP32_ID` を他と重ならない0x10の倍数にして書き込む | 1.1 |
| 3 | CAN ID(`ESP32_ID + 番号`)を、機構の担当ノードの定数に書く | 2.2 |
| 4 | GUIで回転方向とゲインを決める | 3 |
| 5 | 担当ノード(Action Server)に、保存して定期送信する形で組み込む | 2.2 |
| 6 | Dynamixelなら、`dyna_params.yaml` にIDとモードを追加し、トピックで送る | 2.3 |
| 7 | 機構ごとに担当ノードが1つになっているか確認する(同じモーターに2つのノードから送らない) | 2.2 |

---

## 5. うまく動かないとき

| 症状 | 確認すること |
|---|---|
| CANで指令しても動かない | ゲインが0のまま / モードを送っていない / 停止モード中に目標を送った / `can0` が立ち上がっていない(`ip -details link show can0`) |
| しばらく動いた後、急に止まる | ESP32のリセット(シリアルモニタで `Brownout` や `rst:`)。PC側が1回しか送っていない |
| 位置制御で動かない、またはガクッと動く | プロファイル(最大速度・最大加速度)を設定したか |
| 逆に回る、発散する | 回転方向の設定(`set_motor_rot_dir`)とエンコーダーの向きが合っているか |
| 返信が来ない(`read_pos` が `None`) | `ESP32_ID` が0x10の倍数か / 配線と終端抵抗 |
| ESP32が起動しない | GPIO12、2、15に、起動時にHIGHやLOWを強制する回路がつながっていないか |
| Dynamixelが動かない | ボーレート(`dyna_lib.py` の `BAUDRATE` と本体の設定)/ ポート名 / ハードウェアエラーでトルクが切れていないか(電源を入れ直す) |
| Dynamixelの反応が遅い | low_latency の設定(`scripts/install_udev.sh`)/ ボーレートが115200のまま |
| IMUの値が届かない | `receive_packet` に渡す形式が `"<BI9fB"` か / ポート名 / BNO055の初期化失敗(シリアルに「初期化失敗」が出続ける) |
