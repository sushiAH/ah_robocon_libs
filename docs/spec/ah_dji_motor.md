# ah_dji_motor 仕様書

> ライブラリは `firmware/lib/ah_dji_motor/` にあります。PCとの通信部分は `firmware/lib/ah_esp32_25625/`(`docs/spec/ah_can_libraries_for_esp32.md` の「ah_esp32_25625」の章)、使用例は `firmware/apps/robomaster_ctrl/` です。

## 概要

DJIのロボマスモーター **M3508(C620)** と **M2006(C610)** を、ESP32の内蔵CAN(TWAI)で制御するライブラリです。
以前使っていた `DJIMotorCtrlESP` を参考に、次の方針で作り直しました。

- クラス・継承・STL・lambdaを使わず、**構造体 + 関数** で書く(`ah_pid_esp` と同じスタイル)
- 単位を **出力軸の deg・rps** にそろえ、PCからは **DCモーター版とまったく同じ関数・同じ制御テーブル** で操作できるようにする
- 位置制御の台形プロファイルには、DCモーター版と同じ `ah_pid_controller` の `calc_profile_vel` を使う
- タスクは1つにまとめ、「受信 → 全モーターの制御計算 → 電流送信」を1 msごとに順番に行う
- ESP32に依存しない計算部分を分け、PC上でシミュレーションテストできるようにする

| ファイル | 内容 | ESP32への依存 |
|---|---|---|
| `ah_dji_motor.h` / `.cpp` | 構造体、フィードバックの解析、制御の計算、指令の設定関数 | なし(PCでもコンパイルできる) |
| `ah_dji_bus.h` / `.cpp` | TWAIドライバ、1 msの制御タスク、ミューテックス、バスオフからの復帰 | あり |

### 依存

| ライブラリ | 使う機能 |
|---|---|
| `ah_pid_controller` | `calc_profile_vel`(台形プロファイル) |
| `operating_mode` | 動作モードの番号 |
| ESP-IDF `driver/twai.h` | CANの送受信(`ah_dji_bus.cpp` のみ) |
| FreeRTOS | タスク、ミューテックス(`ah_dji_bus.cpp` のみ) |

`DJIMotorCtrlESP` と、それが使っていた `HXC_CAN` / `HXC_TWAI` は不要になりました。

## 対応モーター

| 定数 | モーター | ESC | 減速比 `gear_ratio` | 電流指令の上限 `max_current` |
|---|---|---|---|---|
| `DJI_M3508` | M3508(P19) | C620 | $3591/187 \approx 19.20$ | 16384(= 20 A) |
| `DJI_M2006` | M2006(P36) | C610 | 36 | 10000(= 10 A) |

M3508の減速比は、実際のギア比 $3591/187$ を使っています(`DJIMotorCtrlESP` は19.0で計算していたので、約1 %の差があります)。

## DJIのCAN通信(ESC側)

1 Mbps、標準IDです。

### フィードバック(ESC → ESP32、約1 kHz)

ID:$\mathtt{0x200} + \text{ESC ID}$(ESC IDは1〜8)

| バイト | 内容 | 型 |
|---|---|---|
| 0–1 | ローターの角度(0〜8191、1回転 = 8192) | uint16(上位バイトが先) |
| 2–3 | ローターの回転数[rpm] | int16 |
| 4–5 | 実際の電流 | int16 |
| 6 | 温度[℃] | uint8 |

### 電流指令(ESP32 → ESC)

| ID | 対象 | データ |
|---|---|---|
| `0x200` | ESC ID 1〜4 | 4台分の電流指令(int16、上位バイトが先)を、ID順に8バイト |
| `0x1FF` | ESC ID 5〜8 | 同上 |

## データ構造

### `struct dji_feedback`

| メンバ | 内容 |
|---|---|
| `angle` | ローターの角度(0〜8191) |
| `rpm` | ローターの回転数[rpm] |
| `current` | 実際の電流(ESCの値) |
| `temperature` | 温度[℃] |
| `count` | 多回転のローターカウント(1回転 = 8192) |
| `last_angle` | 前回の角度(折り返しの判定用) |
| `last_update_ms` | 最後に受信した時刻[ms] |
| `received` | 1回でも受信したか |

### `struct dji_pid`

| メンバ | 内容 |
|---|---|
| `kp`, `ki`, `kd` | ゲイン |
| `i_limit` | I項の上限 |
| `out_limit` | 出力の上限 |
| `integral` | I項 |
| `pre_error` | 前回の偏差 |

### `struct dji_motor`

| メンバ | 内容 | 単位 |
|---|---|---|
| `esc_id` | ESCに設定したID(1〜8) | – |
| `type` | `DJI_M3508` / `DJI_M2006` | – |
| `gear_ratio`, `max_current` | 上の表の値 | – |
| `fb` | フィードバック | – |
| `mode` | 動作モード(`operating_mode.h`) | – |
| `pre_mode` | 前回の制御で使ったモード(切り替えの検出用) | – |
| `rot_dir` | 回転方向(0:そのまま、1:反転) | – |
| `online` | フィードバックが届いているか | – |
| `goal_pos` | 目標角度 | deg(出力軸) |
| `goal_vel` | 目標速度 | rps(出力軸) |
| `goal_current` | 目標電流(電流直接指令モード) | ESCの値 |
| `origin_count` | 角度0のローターカウント(停止モードを抜けた位置) | カウント |
| `limit_min`, `limit_max` | 範囲制限(`limit_max > limit_min` のときだけ有効。初期値0で無効、停止モードで解除) | deg(出力軸) |
| `pos_pid` | 位置PID(偏差[deg] → 速度の補正[deg/s]) | – |
| `vel_pid` | 速度PID(偏差[ローターrpm] → 電流指令) | – |
| `max_vel`, `max_acc` | 台形プロファイルの最大速度・最大加速度 | deg/s、deg/s² |
| `smooth_target` | プロファイルが作った目標角度 | deg |
| `v_state` | プロファイルの速度 | deg/s |
| `output_current` | 今回の電流指令 | ESCの値 |

## 計算式

記号:$c$ = ローターカウント、$c_0$ = `origin_count`、$G$ = 減速比、$s$ = 回転方向の符号(`rot_dir` = 0 なら +1、1 なら −1)、$n$ = ローターの回転数[rpm]

### 多回転カウント(`dji_parse_feedback`)

$$
\Delta = a_k - a_{k-1}, \qquad
\Delta \leftarrow
\begin{cases}
\Delta - 8192 & (\Delta > 4096) \\
\Delta + 8192 & (\Delta < -4096) \\
\Delta & (\text{それ以外})
\end{cases}, \qquad
c \leftarrow c + \Delta
$$

1 ms(ESCのフィードバック周期)の間にローターが半回転以上回らなければ、正しく数えられます。半回転/msは30000 rpmにあたり、M3508のローターの最高回転数(約9000 rpm)より十分大きいです。
最初に受信したときは、$c = 0$ から数え始めます。

### 出力軸の角度と速度

$$
\theta = s \cdot \frac{c - c_0}{8192} \cdot \frac{360}{G} \ [\text{deg}], \qquad
\omega = s \cdot \frac{n}{60\,G} \ [\text{rps}]
$$

M3508では、出力軸1度 ≈ 432.4カウントです。

### PID(`run_pid`)

$$
\begin{aligned}
I_k &= \mathrm{sat}(I_{k-1} + K_i\, e_k\, \Delta t,\ I_{\max}) \\
u_k &= \mathrm{sat}\!\left(K_p\, e_k + I_k + K_d\, \frac{e_k - e_{k-1}}{\Delta t},\ U_{\max}\right)
\end{aligned}
$$

### 速度制御(`velocity_mode`)

出力軸の目標速度 $\omega^*$[rps]とのずれを、**ローターのrpm** に直してPIDに入れ、電流指令を決めます。

$$
e = (\omega^* - \omega) \cdot 60\,G \ [\text{rpm}], \qquad
i^* = s \cdot \mathrm{sat}(\mathrm{PID}_{\text{vel}}(e),\ i_{\max})
$$

ローターのrpmで計算するので、ゲインの大きさは `DJIMotorCtrlESP` の速度PIDとほぼ同じ感覚で使えます。

### 位置制御(`encoder_position_mode`)

台形プロファイルの速度を **前送り(フィードフォワード)** し、位置PIDの補正を足して、速度制御に渡します。

$$
\begin{aligned}
\theta_{\text{ref}},\ v_{\text{ref}} &= \text{Profile}(\theta^*, \theta_{\text{ref}}, v_{\text{ref}}, V_{\max}, A_{\max}, \Delta t) \\
\omega^* &= \frac{v_{\text{ref}} + \mathrm{PID}_{\text{pos}}(\theta_{\text{ref}} - \theta)}{360} \ [\text{rps}]
\end{aligned}
$$

プロファイルはDCモーター版と同じ関数(`calc_profile_vel`)です。$V_{\max}$ か $A_{\max}$ が0なら、目標へステップ状に向かいます(位置PIDの出力上限 `out_limit` で速度が制限されます)。

### 電流直接指令(`pwm_mode`)

$$
i^* = s \cdot \mathrm{sat}(\text{goal\_current},\ i_{\max})
$$

DCモーター版の「PWM直接出力」の代わりです。PCから送る値(アドレス3)は、ESCの電流指令の値(M3508:±16384 = ±20 A、M2006:±10000 = ±10 A)として扱います。

## 動作モード

| モード | 番号 | 処理(1 msごと) |
|---|---|---|
| `stop_mode` | 0 | 電流0。角度の原点を今の位置にし、目標角度・目標速度・目標電流を0にし、PIDをリセットし、範囲制限を解除 |
| `encoder_position_mode` | 1 | 位置制御 |
| `potentio_position_mode` | 2 | 対応しない(停止と同じ) |
| `velocity_mode` | 3 | 速度制御 |
| `pwm_mode` | 4 | 電流直接指令 |
| `air_mode` | 5 | 対応しない(停止と同じ) |

**モードが変わった最初の周期** に、PIDをリセットし、プロファイルの目標角度を今の角度に合わせます(急に動かないように)。

DCモーター版と同じく、停止モードを抜けた位置が角度0になります。DCモーター版と違い、停止モードでは **目標電流も0に戻します**(電流直接指令モードに入った瞬間に、前回の値で回らないように)。

### オフライン

最後のフィードバックから100 ms(`DJI_OFFLINE_MS`)以上たつと、そのモーターを「オフライン」とし、電流指令を0にしてPIDをリセットします。フィードバックが戻ると、モードの切り替えと同じ手順で制御を再開します(位置制御なら、その時点の角度から再開)。

### 範囲制限

DCモーター版のエンコーダーの範囲制限と同じ働きです(制御テーブルのアドレス21・22)。出力軸の角度が範囲の端に達したら、**範囲の外へ向かう電流だけ** を0にします(内側へ戻る電流は通す)。位置制御では、目標角度も範囲に収めます。どのモードでも働きます。

- 判定は回転方向をそろえた向き(角度と同じ符号)で行うので、`rot_dir` が1でも正しく働きます。
- 角度の原点は停止モードを抜けた位置なので、停止モードに入ると範囲制限を解除します(ずれた範囲が残らないように)。停止のあとに送ってください。
- 電流を0にするだけなので、**惰性で進みます**(シミュレーションでは、電流800で端に達してから200 msで約125°)。範囲制限の位置は、壊れる位置から十分な余裕をとってください。速度制御で目標0にすれば、ブレーキとして使えます。

### 回転方向(`rot_dir`)

DCモーター版の回転方向は、PWMの向きだけを反転します(エンコーダーの符号は変わりません)。DJIモーターでは、角度・速度のフィードバックも同じモーターから来るので、**電流指令と角度・速度の符号を両方反転** します。そのため、正の方向がそのまま逆になります。向きを変えたときは、モードの切り替えと同じように制御をやり直します。

## 既定のゲイン

`dji_init_motor` で、次の値に初期化されます。PCからゲインを送れば上書きされます。

| | Kp | Ki | Kd | I項の上限 | 出力の上限 |
|---|---|---|---|---|---|
| 位置PID | 10 | 0 | 0 | 360 | 1800 deg/s |
| 速度PID | 8 | 300 | 0 | `max_current` | `max_current` |

この値は、後述のシミュレーションで決めた初期値です。実機の負荷に合わせて調整してください。

**ゲインの単位はDCモーター版と違います。**

| | DCモーター版 | DJI版 |
|---|---|---|
| 位置PID | 偏差[deg] → PWM | 偏差[deg] → 速度の補正[deg/s] |
| 速度PID | 偏差[rps] → PWMの増分 | 偏差[ローターrpm] → 電流指令 |

## 制御タスク(`ah_dji_bus.cpp`)

`dji_bus_init` で起動するタスク(優先度5、スタック4096)が、1 msごとに次を行います。

1. 経過時間 $\Delta t$ を `micros()` で測る(0.5〜10 msの範囲に収める)
2. ミューテックスを取る
3. TWAIの受信キューにあるフィードバックをすべて読み、`dji_parse_feedback` で該当モーターに書き込む
4. 登録されている全モーターについて `dji_update_control` で電流指令を計算する
5. ID 1〜4 があれば `0x200`、5〜8 があれば `0x1FF` で電流指令を送る(登録されているモーターがあれば、0でも毎回送る)
6. ミューテックスを返す
7. バスオフになっていたら復帰を開始し、止まっていたら再開する

指令の設定関数(`dji_set_*`)と読み出し関数(`dji_get_*`)は、同じミューテックスを取ってから値を読み書きします。そのため、PCからの受信タスクと制御タスクの間で、値が混ざることはありません。

## 関数

### 計算部(`ah_dji_motor.cpp`)

| 関数 | 処理 |
|---|---|
| `dji_init_motor(esc_id, type, m)` | 種類に応じた減速比・電流上限と既定のゲインで初期化する(停止モード) |
| `dji_parse_feedback(data, now_ms, fb)` | フィードバック8バイトを解析し、多回転カウントを更新する |
| `dji_feedback_id(esc_id)` | フィードバックのCAN ID($\mathtt{0x200}$ + ESC ID)を返す |
| `dji_calc_pos_deg(m)` / `dji_calc_vel_rps(m)` | 出力軸の角度・速度を計算する(ロックなし) |
| `dji_update_control(m, now_ms, dt)` | オフライン判定とモードに応じた制御を1周期行い、電流指令を返す |
| `dji_pack_currents(currents, data)` | 4台分の電流指令を8バイトに詰める |

### 設定・読み出し(ロックあり)

| 関数 | 書き込む先 | 単位 |
|---|---|---|
| `dji_set_mode(mode, m)` | `mode` | – |
| `dji_set_pos(deg, m)` | `goal_pos` | deg |
| `dji_set_vel(rps, m)` | `goal_vel` | rps |
| `dji_set_current(value, m)` | `goal_current` | ESCの値 |
| `dji_set_pos_p_gain` / `_i_` / `_d_` | `pos_pid` のゲイン | – |
| `dji_set_vel_p_gain` / `_i_` / `_d_` | `vel_pid` のゲイン | – |
| `dji_set_rot_dir(dir, m)` | `rot_dir`(変わったら制御をやり直す) | – |
| `dji_set_profile_vel(v, m)` / `dji_set_profile_accel(a, m)` | `max_vel` / `max_acc` | deg/s、deg/s² |
| `dji_set_limit_min(deg, m)` / `dji_set_limit_max(deg, m)` | `limit_min` / `limit_max`(停止モードで解除) | deg |
| `dji_get_current_pos(m)` / `dji_get_current_vel(m)` | 出力軸の角度・速度を返す | deg、rps |

### ESP32部(`ah_dji_bus.cpp`)

| 関数 | 処理 |
|---|---|
| `dji_bus_init(tx_pin, rx_pin)` | TWAIを1 Mbps・全ID受信で開始し、ミューテックスと制御タスクを作る。失敗したら1を返す |
| `dji_bus_add_motor(m)` | ESC IDの位置にモーターを登録する |
| `dji_lock()` / `dji_unlock()` | ミューテックスを取る・返す(`dji_bus_init` の前は何もしない) |

## 使い方

```cpp
#include <ah_dji_bus.h>
#include <ah_dji_motor.h>
#include <operating_mode.h>

struct dji_motor motor_1;

void setup()
{
    dji_init_motor(1, DJI_M3508, &motor_1);
    dji_bus_init(5, 4);
    dji_bus_add_motor(&motor_1);
    dji_set_mode(velocity_mode, &motor_1);
    dji_set_vel(1.0, &motor_1);
}
```

PCからCANで操作する場合は、`firmware/apps/robomaster_ctrl` をそのまま使います(`docs/usage.md` の1.2)。

## DJIMotorCtrlESP との違い

| 項目 | DJIMotorCtrlESP | ah_dji_motor |
|---|---|---|
| 書き方 | クラス、継承、仮想関数、`std::map`、`std::function`、lambda | 構造体 + 関数 |
| CANドライバ | `HXC_CAN` / `HXC_TWAI`(別ライブラリ) | ESP-IDFのTWAIドライバを直接使う |
| タスク | CANバスごとに1つ + モーターごとに最大2つ | 全体で1つ(受信 → 制御 → 送信を順番に) |
| 単位 | ローターのカウント、出力軸のrpm | 出力軸の deg、rps |
| 速度制御 | 速度の偏差 + 目標速度を積分した位置の偏差 × 係数 | 速度の偏差のPID |
| 位置制御 | 位置PIDの出力を目標速度にする | 台形プロファイルの速度の前送り + 位置PIDの補正 |
| ゲインの設定 | 0を渡した項目は変更しない | 送った値をそのまま設定する(0にもできる) |
| 対応モーター | M3508、M2006、GM6020 | M3508、M2006 |
| 加速度制限・位置→電流の関数 | あり | なし(位置制御は台形プロファイルで代わりにする) |
| バスオフからの復帰 | なし | あり |

## テスト

`tests/dji_sim/run.sh` で、PC上のシミュレーションテストを実行できます(GitHub Actionsでも毎回実行されます)。

モーターのモデルは、公開されている仕様から作ったおおよそのものです(ローター慣性、トルク定数、回転数による電流の頭打ち、ESCの電流応答の遅れ0.5 ms)。応答の速さは実機と違うので、ここで確かめているのは **制御の作りが正しく動くこと** です。

| テスト | 結果(作成時) |
|---|---|
| 角度の折り返し | 8000 → 8150 → 100 → 300 → 8100 で +100カウント |
| 電流指令のバイト順 | 上位バイトが先 |
| M3508 速度 1.0 rps | 約0.09秒で±2 %以内、定常値 1.0000 rps |
| M2006 速度 1.0 rps | 約0.10秒で±2 %以内、定常値 1.0000 rps |
| M3508 速度制御中に出力軸へ2 N·mの負荷 | 0.61 rpsまで下がり、1秒後に1.000 rpsへ回復 |
| M3508 位置 1000°(360 deg/s、720 deg/s²) | 約3.35秒で±1°以内、行き過ぎなし、最終誤差0.03° |
| M3508 位置 90°(プロファイルなし) | 行き過ぎ0.01°、最終誤差0.003° |
| 回転方向の反転 | 報告値 +1.0 rps、モーターは逆回転 |
| オフライン | 99 msではオンライン、101 msで電流0、復帰後に1.0 rpsへ戻る |
| 停止モード | 角度が0になり、電流0、目標値0 |
| 電流直接指令 | 3000 → 3000、20000 → 16384(上限) |
| 制御テーブルのフレーム | DCモーター版と同じ形式で、モード・速度・負の角度・ゲイン・読み出しが正しく処理される |
| 範囲制限(電流指令、`rot_dir` 0と1) | ±90°の範囲で電流800を送ると、90°を越えた時点で外向きの電流が0になり、内向き(−800)は通る。惰性で200 msに約125°進む |
| 範囲制限(位置制御) | −50〜100°の範囲で200°を目標にすると、100.00°で止まる(最大100.02°) |
| 範囲制限(テーブルと停止) | アドレス21・22で−100〜100°が設定され、停止モードで0(解除)に戻る |

このほか、次も確かめています。

- **PCから通しで動かす試験**:`ah_python_can` → 仮想CAN → `dji_handle_pc_frame` → 制御 → モデル → 返信。速度1.2 rps、角度180°・−90°を指定どおりに動かして読み出せた。
- **ESP32用のビルド**:Arduinoコア2.0.17(`espressif32 @ 6.9.0` と同じ)とXtensaのgcc 8.4で、`robomaster_ctrl` のコンパイル(`-Wall -Wextra` で新しいファイルに警告なし)とリンクができた。

**実機では試していません。** 最初は、モーターを機構から外した状態で、速度制御 → 位置制御の順に確かめ、ゲインを調整してください。

## 注意点

- ESCのIDとPCから見たモーター番号は別です。対応は `robomaster_ctrl` の `motors[]` の並び順で決まります(`motors[0]` がCAN ID `ESP32_ID + 0`)。
- 停止モードでは電流を0にするだけなので、モーターは惰性で回ります(ブレーキはかからない)。その場で止めておきたいときは、速度モードで目標0にしてください。
- 台形プロファイルの最後の20°未満は、DCモーター版と同じく一気に目標へ寄せます。位置PIDで追従するので、ステップ状の小さな動きになります。
- 制御タスクの優先度は5、PC側(MCP2515)の受信タスクは4です。PCからの通信が混んでも、制御の周期が優先されます。
- このライブラリは `DJIMotorCtrlESP`(GPL-3.0-or-later、作者 qingmeijiupiao)を参考に作成しました。ライセンスの扱いは `firmware/lib/ah_dji_motor/NOTICE.md` を見てください。
