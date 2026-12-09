# ah_can_libraries_for_esp32 仕様書

> ライブラリは `firmware/lib/` の `ah_control_table`、`utils`、`ah_esp32_can`、`ah_esp32_25625` に、使用例は `firmware/apps/dc_motor_ctrl/` と `firmware/apps/robomaster_ctrl/` にあります(旧 `examples/`)。

## 概要

PCとESP32をCANでつなぎ、PCからモーターを操作するためのESP32側ライブラリです。
Dynamixelと同じように、「コントロールテーブルのアドレスに値を書く・読む」という方式でやり取りします。

DCモーター版とDJIロボマスモーター版の2種類の受信ライブラリがあり、どちらか一方を使います。

| | DCモーター版 | DJIロボマスモーター版 |
|---|---|---|
| 受信ライブラリ | `ah_esp32_can` | `ah_esp32_25625` |
| PC側のCAN | ESP32内蔵TWAI(GPIO5/4) | 外付けMCP2515(SPI) |
| モーターの制御 | `ah_pid_libraries_for_esp32`(自作PID) | `ah_dji_motor`(内蔵TWAIでESCと通信) |
| メインの例 | `firmware/apps/dc_motor_ctrl/` | `firmware/apps/robomaster_ctrl/` |

## フォルダ構成と章

| 章 | フォルダ | 内容 |
|---|---|---|
| 1 | `ah_control_table/` | コントロールテーブルのアドレス定義 |
| 2 | `utils/` | int32 → 4バイトの変換 |
| 3 | `ah_esp32_can/` | DCモーター版 CAN受信ライブラリ |
| 4 | `ah_esp32_25625/` | DJIロボマスモーター版 CAN受信ライブラリ |
| 5 | `examples/` | ESP32のメインプログラム例 |

## 依存関係

```
examples/dc_motor_ctrl.cpp ──→ ah_esp32_can ──→ ah_control_table, utils
                          └──→ ah_pid_esp(ah_pid_libraries_for_esp32)

examples/robomaster_ctrl.cpp ─→ ah_esp32_25625 ─→ ah_control_table, utils, mcp2515
                            └─→ ah_dji_motor ─→ ah_pid_controller(台形プロファイル)
```

PC側の送信ライブラリは `ah_python_lib_ros_pkg` の `ah_python_can.py` です(`docs/spec/ah_python_lib_ros_pkg.md` 参照)。

## 通信の全体像(共通)

| 項目 | 内容 |
|---|---|
| 通信速度 | 1 Mbps、標準ID |
| 受信ID(PC→ESP32) | `esp32_id + motor_id`(motor_id = 0〜3) |
| 返信ID(ESP32→PC) | 受信ID + 4 |
| 書き込み | `[アドレス, 値(int32、×1000、リトルエンディアン)]` または `[アドレス, 1バイト値]` |
| 読み出し | `[アドレス]` を送ると、4バイトで現在値が返る |
| esp32_id | 0x10の倍数にする(0x010, 0x020, …) |

---

## 1. ah_control_table

フォルダ:`ah_control_table/`

### 概要

PCとESP32の間でやり取りする **コントロールテーブル** のアドレスを定義するヘッダです。
Dynamixelと同じく、「どの変数(アドレス)に、どの値を書く/読むか」という形でモーターを操作します。
CANフレームのデータ1バイト目(`data[0]`)にこのアドレスを入れて送ります。

| ファイル | 内容 |
|---|---|
| `ah_control_table.h` | `enum control_table_addr` の定義のみ |

### アドレス一覧

| 値 | 名前 | 方向 | PCから送る値 | ESP32側での値(DCモーター版) | 型 | DJI版(`ah_esp32_25625`)の対応 |
|---|---|---|---|---|---|---|
| 0 | `OPERATING_MODE_ADDR` | 書込 | モード番号(0〜5) | そのまま | uint8 | 0、1、3、4に対応(2と5は停止と同じ) |
| 1 | `GOAL_POS_ADDR` | 書込 | 目標角度[deg]×1000 | ÷1000 → [deg] | float | 対応 |
| 2 | `GOAL_VEL_ADDR` | 書込 | 目標速度[rps]×1000 | ÷1000 → [rps] | float | 対応 |
| 3 | `GOAL_PWM_ADDR` | 書込 | PWM値×1000 | ÷1000 → 整数PWM | int | 電流指令値として対応 |
| 4 | `CURRENT_POS_ADDR` | 読出 | (要求のみ) | 現在角度[deg]×1000を返信 | int32 | 対応 |
| 5 | `CURRENT_SPEED_ADDR` | 読出 | (要求のみ) | 現在速度[rps]×1000を返信 | int32 | 対応 |
| 6 | `POS_P_ADDR` | 書込 | 位置PID Kp×1000 | ÷1000 | float | 対応(単位が違う) |
| 7 | `POS_I_ADDR` | 書込 | 位置PID Ki×1000 | ÷1000 | float | 対応(単位が違う) |
| 8 | `POS_D_ADDR` | 書込 | 位置PID Kd×1000 | ÷1000 | float | 対応(単位が違う) |
| 9 | `VEL_P_ADDR` | 書込 | 速度PID Kp×1000 | ÷1000 | float | 対応(単位が違う) |
| 10 | `VEL_I_ADDR` | 書込 | 速度PID Ki×1000 | ÷1000 | float | 対応(単位が違う) |
| 11 | `VEL_D_ADDR` | 書込 | 速度PID Kd×1000 | ÷1000 | float | 対応(単位が違う) |
| 12 | `AIR_ADDR` | 書込 | 0 / 1 | そのまま | uint8 | 無視 |
| 13 | `MOTOR_ROT_DIR_ADDR` | 書込 | 0 / 1 | そのまま | uint8 | 対応 |
| 14 | `MAX_PROFILE_VEL` | 書込 | 最大速度[deg/s]×1000 | ÷1000 | float | 対応 |
| 15 | `MAX_PROFILE_ACCEL` | 書込 | 最大加速度[deg/s²]×1000 | ÷1000 | float | 対応 |
| 16 | `FF_VEL_GAIN_ADDR` | 書込 | 速度の前送り係数[PWM/rps]×1000 | ÷1000 | float | 無視(DJI版は位置制御に速度の前送りが最初から入っている) |
| 17 | `FF_ACC_GAIN_ADDR` | 書込 | 加速度の前送り係数[PWM/(rps/s)]×1000 | ÷1000 | float | 無視 |
| 18 | `POT_LIMIT_MIN_ADDR` | 書込 | ポテンショの範囲制限の最小角度[deg]×1000 | ÷1000 | float | 無視 |
| 19 | `POT_LIMIT_MAX_ADDR` | 書込 | ポテンショの範囲制限の最大角度[deg]×1000 | ÷1000 | float | 無視 |
| 20 | `CURRENT_POT_ADDR` | 読出 | (要求のみ) | 最後に読んだポテンショの角度[deg]×1000を返信 | int32 | 返信しない |
| 21 | `ENC_LIMIT_MIN_ADDR` | 書込 | エンコーダーの範囲制限の最小角度[deg]×1000(停止した位置が0。停止すると解除) | ÷1000 | float | 範囲制限の最小角度(出力軸、停止すると解除) |
| 22 | `ENC_LIMIT_MAX_ADDR` | 書込 | エンコーダーの範囲制限の最大角度[deg]×1000(同上) | ÷1000 | float | 範囲制限の最大角度(同上) |

アドレス16、17は前送り(フィードフォワード)、18〜20はポテンショの範囲制限のために追加しました。範囲制限は、最大角度が最小角度より大きいときだけ働き、初期値(どちらも0)では働きません。初期値は0で、0のままなら以前と同じ動きです。式は `docs/spec/ah_pid_libraries_for_esp32.md` の「前送り」を参照してください。

DJI版のゲインの単位と換算は、本書の「ah_esp32_25625」の章と `docs/spec/ah_dji_motor.md` を参照してください。

### 値のスケーリング

実数を整数で送るため、4バイトで送る値はすべて1000倍した int32 にします。

$$
\text{送信値} = \mathrm{int}(x \times 1000), \qquad x = \frac{\text{受信値}}{1000}
$$

int32 の範囲から、送れる実数は $\pm 2147483.647$ までです。分解能は 0.001 です。

1バイトで送る値(モード、エア、回転方向)は1000倍しません。

### 使われている場所

- `ah_esp32_can/ah_esp32_can.cpp`(DCモーター版の受信処理)
- `ah_esp32_25625/ah_esp32_25625.cpp`(DJIモーター版の受信処理)
- PC側では `ah_python_lib/ah_python_can.py` に同じ番号が直接書かれています(このヘッダは読み込んでいません)。番号を変更するときは両方を直す必要があります。

---

## 2. utils

フォルダ:`utils/`

### 概要

CAN送信で使う、バイト列変換の補助関数です。

| ファイル | 内容 |
|---|---|
| `utils.h` | `from_int32_to_bytes` の宣言 |
| `utils.cpp` | `reset_array`、`from_int32_to_bytes` の定義 |

### 関数

#### `void reset_array(uint8_t *array, int length)`

`array[0]` から `array[length-1]` までを0にします。
ヘッダで宣言されていないため、他のファイルからは呼べません。現在はどこからも使われていません。

#### `void from_int32_to_bytes(int32_t data, uint8_t *split_data)`

int32 の値を **リトルエンディアン**(下位バイトが先)の4バイトに分けて、`split_data[0..3]` に入れます。

$$
\begin{aligned}
\text{split\_data}[0] &= d \;\&\; \mathtt{0xFF} \\
\text{split\_data}[1] &= (d \gg 8) \;\&\; \mathtt{0xFF} \\
\text{split\_data}[2] &= (d \gg 16) \;\&\; \mathtt{0xFF} \\
\text{split\_data}[3] &= (d \gg 24) \;\&\; \mathtt{0xFF}
\end{aligned}
$$

負の値は2の補数のまま分解されます。たとえば $-1$ は `FF FF FF FF` になります。受信側で4バイトを組み直して int32 として読めば、元の負の値に戻ります。

`split_data` には4バイト以上の領域が必要です。

### 使われている場所

- `ah_esp32_can/ah_esp32_can.cpp` の `send_frame`
- `ah_esp32_25625/ah_esp32_25625.cpp` の `send_frame`

PC側の同じ処理は `ah_python_lib/ah_python_can.py` の `from_int32_to_bytes` です。

---

## 3. ah_esp32_can(DCモーター版 CAN受信ライブラリ)

フォルダ:`ah_esp32_can/`

### 概要

ESP32内蔵のCANコントローラ(TWAI)で、PCからCANフレームを受け取るライブラリです。
受け取ったフレームの内容を、`ah_pid_esp` の `motor_controller` 構造体(共有変数)に書き込みます。
現在値の読み出し要求が来たときは、現在値をCANで返信します。

- 1台のESP32で最大4モーター(motor_id = 0〜3)を扱います。
- PIDの計算は別タスク(`ah_pid_esp`)が行います。このライブラリは「受信して書き込む」「読んで返信する」だけです。

| ファイル | 内容 |
|---|---|
| `ah_esp32_can.h` | `init_can` の宣言と、依存ヘッダのinclude |
| `ah_esp32_can.cpp` | 送受信・テーブル書き込み・受信タスクの実装 |
| `readme.md` | 開発メモ(既存) |

#### 依存

- `ESP32-TWAI-CAN`(`ESP32Can`、`CanFrame`)
- `ah_control_table.h`(アドレス定義)
- `ah_pid_esp.h`(`motor_controller` と `set_*`/`get_*` 関数)
- `utils.h`(`from_int32_to_bytes`)

### 通信仕様

#### バス設定

| 項目 | 値 |
|---|---|
| 通信速度 | 1 Mbps |
| TXピン | GPIO5 |
| RXピン | GPIO4 |
| 送受信キュー | 各100フレーム |
| ID形式 | 標準ID(11bit) |

#### CAN ID

$$
\begin{aligned}
\text{受信ID}(\text{PC→ESP32}) &= \text{esp32\_id} + \text{motor\_id} \\
\text{返信ID}(\text{ESP32→PC}) &= \text{esp32\_id} + \text{motor\_id} + 4
\end{aligned}
$$

ESP32側では `motor_id = 受信ID & 0x00F` で番号を取り出し、`ctrl[motor_id]` に書き込みます。

例:`esp32_id = 0x050` の場合

| motor_id | PC→ESP32 | ESP32→PC |
|---|---|---|
| 0 | 0x050 | 0x054 |
| 1 | 0x051 | 0x055 |
| 2 | 0x052 | 0x056 |
| 3 | 0x053 | 0x057 |

**esp32_id は 0x10 の倍数にしてください**(0x010, 0x020, …)。
下位4ビットが0でないと `motor_id` が4以上になり、`ctrl[]` の範囲外にアクセスします。
0x10の倍数にしておけば、ボードごとのID範囲は重なりません。返信ID(下位4ビットが4〜7)も、他のボードの受信ID(0〜3)と重なりません。

#### フレーム形式

| 種類 | DLC | data[0] | data[1] | data[2] | data[3] | data[4] |
|---|---|---|---|---|---|---|
| 1バイト書き込み | 2 | アドレス | 値(uint8) | – | – | – |
| 4バイト書き込み | 5 | アドレス | 値 bit0-7 | bit8-15 | bit16-23 | bit24-31 |
| 読み出し要求 | 1 | アドレス(4 or 5) | – | – | – | – |
| 返信 | 4 | 値 bit0-7 | bit8-15 | bit16-23 | bit24-31 | – |

4バイトの値は、実数を1000倍した int32 をリトルエンディアンで並べたものです(本書の「ah_control_table」の章を参照)。
返信フレームにはアドレスが入っていません。PCは、どちらの要求に対する返信かを送った順番で判断します。

#### ハードウェアフィルタ

TWAIのシングルフィルタで、受け取るIDをハードウェアで絞り込みます。

$$
\begin{aligned}
\text{acceptance\_code} &= \text{esp32\_id} \ll 21 \\
\text{acceptance\_mask} &= (\mathtt{0x003} \ll 21) \;|\; \mathtt{0x1FFFFF}
\end{aligned}
$$

TWAIのフィルタは、32bitのうち bit31〜21 が標準IDに対応します。マスクのビットが1の位置は比較しません(don't care)。
このマスクでは、IDの下位2ビットとRTR・データ部分を比較しません。受信される条件は次のとおりです。

$$
\left\lfloor \frac{\text{ID}}{4} \right\rfloor = \left\lfloor \frac{\text{esp32\_id}}{4} \right\rfloor
$$

つまり `esp32_id` 〜 `esp32_id + 3` の4つのIDだけを受け取ります。自分の返信ID(+4〜+7)や、他のボード宛てのフレームは、CPUに届く前に捨てられます。

### 関数

#### `static void send_frame(int tx_frame_id, int32_t send_data_integer)`

1. `from_int32_to_bytes` で値をリトルエンディアンの4バイトに分けます。
2. 標準ID(`extd = 0`)、DLC = 4 のフレームを作り、`data[0..3]` に入れます。
3. `ESP32Can.writeFrame` で送信キューに入れます。送信の成否は確認していません。

#### `static int read_target_from_frame(CanFrame *rxFrame, int32_t *target)`

受信フレームのDLCに応じて、`data[1]` 以降から値を組み立てて `*target` に入れます。$d_i$ は `data[i]` です。

| DLC | 組み立て方 | 戻り値 |
|---|---|---|
| 0, 1 | 何もしない(`*target` は前回の値のまま) | 1 |
| 2 | $d_1$ | 0 |
| 3 | $d_2 \cdot 2^{8} + d_1$ | 0 |
| 4 | $d_3 \cdot 2^{16} + d_2 \cdot 2^{8} + d_1$ | 0 |
| 5 | $d_4 \cdot 2^{24} + d_3 \cdot 2^{16} + d_2 \cdot 2^{8} + d_1$(int32として解釈) | 0 |
| 6以上 | 何もしない | 1 |

符号付きの値として正しく読めるのは、DLC=5(4バイト)のときだけです。DLC 3と4では上位ビットが0で埋まるので、負の値は表せません。
戻り値は呼び出し側で確認していません。

#### `static int write_to_control_table(motor_controller *ctrl, uint8_t table_addr, int32_t data)`

アドレスに応じて、`ah_pid_esp` のセッター関数で共有変数に書き込みます。セッターの中でミューテックスを取ります。

| アドレス | 呼ぶ関数 | 渡す値 |
|---|---|---|
| 0 | `set_mode` | `uint8_t(data)` |
| 1 | `set_pos` | $\mathrm{float}(data / 1000)$ [deg] |
| 2 | `set_vel` | $\mathrm{float}(data / 1000)$ [rps] |
| 3 | `set_pwm` | $\mathrm{int}(data / 1000)$(0方向に切り捨て) |
| 6, 7, 8 | `set_pos_p/i/d_gain` | $data / 1000$ |
| 9, 10, 11 | `set_vel_p/i/d_gain` | $data / 1000$ |
| 12 | `set_air` | `uint8_t(data)` |
| 13 | `set_motor_rot_dir` | `uint8_t(data)` |
| 14 | `set_profile_vel` | $data / 1000$ [deg/s] |
| 15 | `set_profile_accel` | $data / 1000$ [deg/s²] |
| 16 | `set_ff_vel_gain` | $data / 1000$ [PWM/rps] |
| 17 | `set_ff_acc_gain` | $data / 1000$ [PWM/(rps/s)] |
| 18 | `set_pot_limit_min` | $data / 1000$ [deg] |
| 19 | `set_pot_limit_max` | $data / 1000$ [deg] |
| 21 | `set_enc_limit_min` | $data / 1000$ [deg] |
| 22 | `set_enc_limit_max` | $data / 1000$ [deg] |
| その他(4, 5を含む) | 何もしない | 戻り値 = アドレス |

正常に書き込めたときの戻り値は0です。

#### `static int32_t read_current_data(motor_controller *ctrl, uint8_t table_addr, uint8_t motor_id)`

| アドレス | 返す値 |
|---|---|
| 4 (`CURRENT_POS_ADDR`) | $\mathrm{int32}(\text{get\_current\_pos} \times 1000)$ … 角度[deg]×1000 |
| 5 (`CURRENT_SPEED_ADDR`) | $\mathrm{int32}(\text{get\_current\_vel} \times 1000)$ … 速度[rps]×1000 |
| 20 (`CURRENT_POT_ADDR`) | $\mathrm{int32}(\text{get\_current\_pot} \times 1000)$ … ポテンショの角度[deg]×1000(範囲制限が有効なときか、ポテンショ位置制御のときに毎周期更新) |
| その他 | 0 |

int32への変換は0方向への切り捨てです。角度が ±2147483° を超えると(約5965回転)、オーバーフローします。
引数 `motor_id` は使っていません。

#### `static void can_receive_task(void *pvParameters)`

FreeRTOSタスクの本体です。`pvParameters` には `motor_controller` 配列(4要素)の先頭アドレスが渡されます。

無限ループで次を繰り返します。

1. `ESP32Can.readFrame(&rxFrame, portMAX_DELAY)` で、フレームが来るまで待ちます。
2. `read_target_from_frame` で書き込み値を取り出します。
3. $\text{rx\_motor\_id} = \text{identifier} \;\&\; \mathtt{0x00F}$、$\text{table\_addr} = \text{data}[0]$ とします。
4. `write_to_control_table(&ctrl[rx_motor_id], table_addr, target)` で書き込みます。
5. `read_current_data` で現在値を読みます。
6. アドレスが4、5、20のどれかなら、`identifier + 4` のIDで現在値を返信します。

読み出し要求(DLC=1)のときは、手順2で `target` が更新されません。ただし手順4ではアドレス4・5が「その他」に当たるので、何も書き込まれず、問題はありません。

#### `void init_can(int esp32_id, motor_controller *ctrl)`

1. 上記のフィルタ設定(`twai_filter_config_t`)を作ります。
2. `ESP32Can.begin(TWAI_SPEED_1000KBPS, 5, 4, 100, 100, &f_config, nullptr, nullptr)` でTWAIを開始します。一般設定とタイミング設定はライブラリの既定値です。
3. `can_receive_task` を、スタック4096、優先度2、コア指定なしで起動します。

`init_motor_controller` で4モーター分の初期化を終えてから呼んでください。PIDタスク(優先度5)より優先度が低いので、受信処理はPID計算の合間に動きます。

### 処理の流れ(例:モーター1の現在角度を読む)

```
PC                                   ESP32 (esp32_id = 0x050)
 |-- ID 0x051, DLC1, [0x04] -------->|  can_receive_task が受信
 |                                   |  motor_id = 1, addr = 4
 |                                   |  get_current_pos(&ctrl[1]) × 1000
 |<-- ID 0x055, DLC4, [b0 b1 b2 b3] -|  返信
```

### 注意点

- `ah_esp32_25625` も同じ名前の `init_can` を定義しています。1つのプロジェクトでリンクできるのは、どちらか一方だけです。
- `can_receive_task` は書き込みと返信だけを行います。アドレスごとの範囲チェックはしていません(たとえば負のPWMやモード番号6以上もそのまま書き込まれます)。
- 返信フレームにアドレスが入っていないので、位置と速度の要求を連続で送ったとき、PC側で返信の取り違えが起こりえます。

---

## 4. ah_esp32_25625(DJIロボマスモーター版 CAN受信ライブラリ)

フォルダ:`ah_esp32_25625/`

### 概要

DJIのロボマスモーター(M3508、M2006)をPCから操作するためのライブラリです。
ESP32にCANを2系統持たせ、次のように使い分けます。

| 系統 | ハードウェア | 相手 | 担当 |
|---|---|---|---|
| PC側 | 外付けMCP2515(SPI接続) | PC | このライブラリ |
| モーター側 | ESP32内蔵TWAI | DJIモーター(C620/C610 ESC) | `ah_dji_motor`(`docs/spec/ah_dji_motor.md`) |

PCから受け取った指令を、`ah_dji_motor` の設定関数(`dji_set_*`)で渡します。モーターの速度・位置の制御は、`ah_dji_motor` の制御タスクが1 msごとに行います。

**PCからは、DCモーター版(`ah_esp32_can`)とまったく同じ形式で操作できます。** アドレス、単位(出力軸の deg・rps)、1000倍の約束、読み出しの返信がすべて同じなので、`ah_python_can` の関数やGUIをそのまま使えます。

以前は `DJIMotorCtrlESP` を使っていましたが、`ah_dji_motor` に置き換えました。これに合わせて、以前の版にあった次の問題も解消しています。

| 以前の問題 | 今の動き |
|---|---|
| 目標位置を「整数に切り捨ててから×20」していた(度の換算になっていない) | 出力軸の deg をそのまま使う |
| 返信を1000倍していなかった(位置はローターのカウント、速度はrpm) | 角度[deg]・速度[rps]を1000倍して返す |
| ゲインを0に戻せなかった | 送った値をそのまま設定する |
| モードは停止(0)しか受け付けなかった | 位置・速度・電流直接指令・停止に対応 |
| 回転方向・プロファイル(アドレス13〜15)に対応していなかった | 対応 |

| ファイル | 内容 |
|---|---|
| `ah_esp32_25625.h` | `init_can` の宣言と、依存ヘッダのinclude |
| `ah_esp32_25625.cpp` | MCP2515の送受信、割り込みと受信タスク |
| `ah_dji_table.h` / `.cpp` | PCからのフレームを `ah_dji_motor` の指令に変える処理(ESP32に依存しないので、PCでテストできる) |

#### 依存

- `mcp2515.h`(autowp版 arduino-mcp2515。`MCP2515`、`struct can_frame`)
- `SPI.h`
- `ah_dji_motor`(`ah_dji_motor.h`、`ah_dji_bus.h`)
- `ah_control_table.h`、`operating_mode.h`、`utils.h`

#### 役割の分け方

| 層 | ファイル | 知っていること |
|---|---|---|
| アプリ | `robomaster_ctrl/src/main.cpp` | ピン、ESP32_ID、モーターの種類とESC ID(設定値はすべてここに置く) |
| PCとの通信 | `ah_esp32_25625.cpp` | MCP2515の使い方だけ。モーターの中身は知らない |
| 指令の変換 | `ah_dji_table.cpp` | コントロールテーブルのアドレス → `dji_set_*` の対応だけ。通信の方法は知らない |
| モーター制御 | `ah_dji_motor` | DJIモーターの制御だけ。PCやコントロールテーブルは知らない |

アプリが include するのは `ah_esp32_25625.h` だけです。このヘッダが `ah_dji_motor.h`、`ah_dji_bus.h`、`ah_dji_table.h` を含むので、モーターの初期化関数も使えます。`mcp2515.h` や `SPI.h` は `.cpp` の中だけで使い、アプリには見せません。

### ピン設定(`struct mcp2515_pins`)

ピンはライブラリに書かず、アプリから `init_can` に渡します。`robomaster_ctrl` での値は次のとおりです。

| メンバー | GPIO | 用途 |
|---|---|---|
| `cs` | 17 | MCP2515 チップセレクト |
| `sck` | 18 | SPI クロック |
| `miso` | 19 | SPI MISO |
| `mosi` | 23 | SPI MOSI |
| `int_pin` | 14 | MCP2515 割り込み出力(LOWで受信あり) |
| `reset` | 12 | MCP2515 リセット(HIGHで動作) |

GPIO12はESP32のブート時ストラッピングピンです。起動時に外部回路でHIGHになると、フラッシュ電圧の設定が変わって起動できないことがあります。

### ファイル内の変数(すべて `static`)

| 変数 | 内容 |
|---|---|
| `MCP2515 *mcp2515` | MCP2515ドライバ。`init_can` の中で1回だけ作る |
| `struct mcp2515_pins pc_pins` | 渡されたピンのコピー |
| `struct dji_motor **pc_motors` | PCのモーター番号0〜3に対応するモーター |
| `TaskHandle_t pc_task` | 受信タスクのハンドル。割り込みハンドラから通知を送るのに使う |

### 通信仕様

#### バス設定(PC側)

| 項目 | 値 |
|---|---|
| 通信速度 | 1 Mbps |
| MCP2515の水晶 | 16 MHz |
| SPIクロック | 8 MHz |
| ID形式 | 標準ID(11bit) |

#### CAN IDとフレーム形式

`ah_esp32_can` と同じです(本書の「ah_esp32_can」の章を参照)。

$$
\text{受信ID} = \text{esp32\_id} + \text{motor\_id}, \qquad \text{返信ID} = \text{受信ID} + 4
$$

ただし `motor_id` は `motors[]` の添字(0〜3)です。DJIモーター側のID(ESCに設定した1〜4など)とは別のものです。対応は `motors[]` 配列の並び順で決まります。

#### ハードウェアフィルタ

MCP2515の2つの受信バッファ(RXB0、RXB1)に、同じマスクとフィルタを設定します。

| 設定 | 値 |
|---|---|
| MASK0、MASK1 | `0x7FC` |
| RXF0〜RXF5 | `esp32_id` |

MCP2515のマスクは、ビットが1の位置だけを比較します。受信される条件は次のとおりです。

$$
(\text{ID} \;\&\; \mathtt{0x7FC}) = (\text{esp32\_id} \;\&\; \mathtt{0x7FC})
$$

つまり `esp32_id` 〜 `esp32_id + 3` の4つのIDだけを受け取ります。

### 関数

#### `ah_dji_table.cpp`

**`int dji_read_target(const uint8_t *data, int dlc, int32_t *target)`**

DCモーター版の `read_target_from_frame` と同じです。DLCに応じて `data[1]` 以降から値を組み立てます(DLC=5のときだけ、符号付きint32として正しく読めます)。組み立てられないとき(DLC 0、1、6以上)は1を返します。

**`int dji_write_to_control_table(struct dji_motor *m, uint8_t table_addr, int32_t data)`**

$x = data / 1000$ とします。

| アドレス | 呼ぶ関数 | 渡す値 |
|---|---|---|
| 0(モード) | `dji_set_mode` | `data`(0、1、3、4に対応。2と5は停止と同じ) |
| 1(目標位置) | `dji_set_pos` | $x$ [deg] |
| 2(目標速度) | `dji_set_vel` | $x$ [rps] |
| 3(目標PWM) | `dji_set_current` | $\mathrm{int}(x)$(ESCの電流指令の値) |
| 6、7、8 | `dji_set_pos_p/i/d_gain` | $x$ |
| 9、10、11 | `dji_set_vel_p/i/d_gain` | $x$ |
| 13(回転方向) | `dji_set_rot_dir` | `data` |
| 14、15 | `dji_set_profile_vel` / `dji_set_profile_accel` | $x$ [deg/s]、[deg/s²] |
| 12(エア)、その他 | 何もしない | 戻り値 = アドレス |

**`int32_t dji_read_current_data(struct dji_motor *m, uint8_t table_addr)`**

| アドレス | 返す値 |
|---|---|
| 4 | $\mathrm{int32}(	ext{dji\_get\_current\_pos} \times 1000)$ … 角度[deg]×1000 |
| 5 | $\mathrm{int32}(	ext{dji\_get\_current\_vel} \times 1000)$ … 速度[rps]×1000 |
| その他 | 0 |

**`int dji_handle_pc_frame(can_id, data, dlc, motors, reply_id, reply_value)`**

PCからの1フレームを処理します。

1. $	ext{motor\_id} = 	ext{can\_id} \;\&\; \mathtt{0x00F}$ を求めます。0〜3の範囲外か、`motors[motor_id]` が空なら何もしません。
2. アドレスが4か5なら、`reply_id = can_id + 4` と現在値を設定し、1を返します(返信が必要)。
3. それ以外は `dji_read_target` で値を取り出し、`dji_write_to_control_table` で書き込みます。0を返します。

DCモーター版は、モーター番号の範囲を確かめていませんでした。この版では0〜3に限っています。

#### `ah_esp32_25625.cpp`

**`static void send_frame(uint32_t can_id, int32_t value)`**

値をリトルエンディアンの4バイトに分け、DLC=4、標準IDのフレームにしてPCへ送ります。送信の成否は確認していません。

**`static void mcp2515_isr()`**

`int_pin` が立ち下がったときに呼ばれる割り込みハンドラです。`vTaskNotifyGiveFromISR` で受信タスクに通知を送り、必要ならすぐに切り替えます。

**`static void process_frames()`**

`readMessage` が成功する間、フレームを `dji_handle_pc_frame` に渡します。返信が必要なら `send_frame` で返します。

**`static void can_receive_task(void *pvParameters)`**

`int_pin` がHIGH(受信なし)なら割り込みの通知が来るまで眠り、LOWなら溜まった通知を消してすぐ `process_frames` を呼びます。これを繰り返します。

**`static void enable_rx_interrupts_only()`**

SPIで WRITE 命令(0x02)を送り、MCP2515の CANINTE(0x2B、割り込み許可レジスタ)を 0x03 にします。受信バッファ0・1の割り込みだけが有効になります。

MCP2515ライブラリの `reset()` は、受信に加えてエラー割り込み(ERRIF、MERRF)も有効にします。エラー割り込みのフラグは受信処理では消えないので、そのままでは INT ピンが LOW に張り付き、受信を待てなくなります。ライブラリにはこのレジスタを書く公開関数がないため、ここだけSPIで直接書いています。

以前の版は、受信のたびに同じレジスタを BIT MODIFY で書き直していました。`reset()` 以外でこのレジスタは変わらないので、初期化で1回書けば同じ効果になります。

**`static int setup_mcp2515(int esp32_id)`**

1. `reset()`、`setBitrate(CAN_1000KBPS, MCP_16MHZ)` を行います。
2. マスク2つを 0x7FC、フィルタ6つを `esp32_id` にします(上記)。
3. `enable_rx_interrupts_only()` を呼びます。
4. ノーマルモードにします。

| 戻り値 | 意味 |
|---|---|
| 0 | 成功 |
| 1 | `reset` に失敗(SPIの配線、CS、電源を確認) |
| 2 | `setBitrate` に失敗 |
| 3 | ノーマルモードにできない |

**`int init_can(int esp32_id, const struct mcp2515_pins *pins, struct dji_motor **motors)`**

1. 2回目の呼び出しなら4を返します。
2. ピンとモーターの配列を保存し、`reset` ピンをHIGHにして10 ms待ちます。
3. `SPI.begin(sck, miso, mosi, cs)` を行ってから、MCP2515ドライバを作ります(SPIクロック 8 MHz)。
4. `setup_mcp2515` を呼び、失敗したらその値を返します。
5. 受信バッファに残っているフレームを空読みします。
6. `int_pin` を `INPUT_PULLUP` にし、受信タスク(スタック4096、優先度4)を起動して、割り込みを有効にします。0を返します。

手順3の順番には意味があります。MCP2515ライブラリは、SPIを渡さずに作ると中で `SPI.begin()` を引数なしで呼びます。ESP32では2回目以降の `SPI.begin` は無視されるので、以前の版では指定したSPIのピンが効いていませんでした(既定のピンが 18、19、23 で、たまたま同じだったので動いていた)。今の版は先に指定したピンで `SPI.begin` してから、そのSPIをライブラリに渡します。

受信タスクの優先度は、モーターの制御タスク(5)より1つ低い4です。PCからのフレームが続けて届いても、1 ms周期の制御が遅れないようにするためです。

DJIモーター側のCAN(`dji_bus_init`)とモーターの登録は、`init_can` より前に済ませておきます(`robomaster_ctrl` の `setup()` を参照)。

### 注意点

- ゲインの単位はDCモーター版と違います(`docs/spec/ah_dji_motor.md` の「既定のゲイン」)。
- 電流直接指令モード(アドレス0に4)の値(アドレス3)は、PWMではなくESCの電流指令の値です(M3508:±16384、M2006:±10000)。
- `ah_esp32_can` と同じ名前の `init_can` を持つので、1つのプロジェクトでどちらか一方しかリンクできません。

## 5. examples

フォルダ:`examples/`

### 概要

CAN受信ライブラリを使うESP32側のメインプログラム(Arduinoの `setup()`/`loop()`)の例です。
どちらもPlatformIOなどで、1つのファームウェアとしてビルドします。

| ファイル | 使うライブラリ | 制御するモーター |
|---|---|---|
| `dc_motor_ctrl.cpp` | `ah_esp32_can` + `ah_pid_esp` | DCモーター4個(エンコーダー/ポテンショ付き) |
| `robomaster_ctrl.cpp` | `ah_esp32_25625` + `ah_dji_motor` | DJI M3508 4個(M2006にも変更可) |

どちらも、初期化が終わると `loop()` の中で `vTaskDelete(NULL)` を呼んで、Arduinoのloopタスク自体を消します。
以後の処理は、ライブラリが起動したFreeRTOSタスク(PIDタスク、CAN受信タスク)だけで動きます。

### dc_motor_ctrl.cpp

#### 定数・変数

| 名前 | 値 | 意味 |
|---|---|---|
| `ESP32_ID` | `0x050` | このボードのCAN ID基準値。受信 0x050〜0x053、返信 0x054〜0x057 |
| `MOTOR_COUNT`、`MAX_OUTPUT_PWM`、`MAX_I_VALUE`、`ENC_RESOLUTION`、`PID_PERIOD_MS` | 4、1000、1000、2048、10 | 下の `init_motor_controller` の引数 |
| `MOTOR_CONFIG[4]` | 4台ともCytron、以前と同じピン | モーターごとのドライバの種類とピン(`docs/spec/ah_pid_libraries_for_esp32.md` の8章) |
| `motor_controller motor[4]` | – | 4モーター分の制御構造体(共有変数) |

#### `disable_wifi()`

`WiFi.disconnect(true)`、`WiFi.mode(WIFI_OFF)`、`btStop()` で、WiFiとBluetoothを止めます。無線を止めることで、消費電力と割り込みによる処理の揺らぎを減らします。

#### `setup()`

1. `Serial.begin(921600)` を行います(デバッグ用。現在は出力していません)。
2. `disable_wifi()` を呼びます。
3. 4モーター分 `init_motor_controller` を呼びます。`MOTOR_CONFIG` 以外の引数はすべて同じです。

   | 引数 | 値 | 意味 |
   |---|---|---|
   | `max_output_pwm` | 1000 | PID出力の上限(LEDCは10bitなので最大1023) |
   | `max_i_value` | 1000 | 位置PIDのI項の上限 |
   | `enc_resolution` | 2048 | エンコーダーの1回転あたりカウント(1逓倍) |
   | `pid_period` | 10 | PID周期[ms] |
   | `motor_id` | 0〜3 | CAN IDの下位と、LEDC・PCNTのチャンネル番号 |
   | `config` | `&MOTOR_CONFIG[i]` | ドライバの種類とピン |

4. `init_can(ESP32_ID, motor)` で、CAN受信タスクを起動します。

#### `loop()`

`vTaskDelete(NULL)` で、自分自身(loopタスク)を削除します。

### robomaster_ctrl.cpp

#### 定数・変数

| 名前 | 値 | 意味 |
|---|---|---|
| `ESP32_ID` | `0x010` | PC側CAN ID基準値。受信 0x010〜0x013、返信 0x014〜0x017 |
| `DJI_TX_PIN`、`DJI_RX_PIN` | GPIO5、GPIO4 | DJIモーター側の内蔵TWAIのピン |
| `struct dji_motor motor_1〜motor_4` | ESC ID 1〜4 | 各モーターの制御構造体 |
| `struct dji_motor *motors[4]` | `{&motor_1, …, &motor_4}` | PC側の motor_id 0〜3 との対応表 |
| `PC_CAN_PINS` | CS 17、SCK 18、MISO 19、MOSI 23、INT 14、RESET 12 | PC側MCP2515のピン(`struct mcp2515_pins`) |

PCから見た motor_id と、ESCのIDの対応は次のとおりです。

| PCのmotor_id | 受信ID | モーター |
|---|---|---|
| 0 | 0x010 | motor_1(ESC ID 1) |
| 1 | 0x011 | motor_2(ESC ID 2) |
| 2 | 0x012 | motor_3(ESC ID 3) |
| 3 | 0x013 | motor_4(ESC ID 4) |

#### `disable_wifi()`

`dc_motor_ctrl.cpp` と同じです。

#### `setup()`

1. `Serial.begin(921600)` を行います。
2. `disable_wifi()` を呼びます。
3. `dji_init_motor(ESC ID, 種類, &motor_n)` で4台を初期化します(今は4台ともM3508)。
4. `dji_bus_init(DJI_TX_PIN, DJI_RX_PIN)` で、DJIモーター側のTWAIと制御タスクを開始します。失敗したらシリアルにメッセージを出します。
5. `dji_bus_add_motor` で4台を登録します。
6. `init_can(ESP32_ID, &PC_CAN_PINS, motors)` で、PC側(MCP2515)の受信タスクを起動します。0以外が返ったら、シリアルに番号を出します。

#### `loop()`

`vTaskDelete(NULL)` で、loopタスクを削除します。

### 注意点

- `dc_motor_ctrl.cpp` と `robomaster_ctrl.cpp` は、どちらも `setup()`/`loop()` を定義しています。また、それぞれが使うライブラリも同じ名前の `init_can` を持っています。そのため、同じビルドに両方を入れることはできません。
- 複数のボードを同じバスにつなぐときは、`ESP32_ID` を0x10ずつずらしてください(本書の「ah_esp32_can」の章を参照)。
- `robomaster_ctrl.cpp` のPC側CANはGPIO17〜19、23(SPI)、14(INT)、12(RESET)を使います(本書の「ah_esp32_25625」の章を参照)。
