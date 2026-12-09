# ah_pid_libraries_for_esp32 仕様書

> ライブラリは `firmware/lib/` の `operating_mode`、`esp32_pcnt`、`ah_encoder_esp32`、`ah_potentio_esp32`、`ah_motor_driver`、`ah_pid_controller`、`ah_pid_esp` にあります。

## 概要

ESP32で、DCモーター最大4個を制御するためのライブラリ群です。
モーターごとにFreeRTOSのタスクを1つ起動し、10ms周期で次のどれかを行います。

- エンコーダーを使った位置制御(台形速度プロファイル付き)
- ポテンショメーターを使った位置制御
- エンコーダーを使った速度制御
- PWMの直接出力
- エア(電磁弁)の出力

通信(CAN受信など)は別のプロジェクト(`ah_can_libraries_for_esp32`)が担当し、`ah_pid_esp` の共有変数を通して目標値を受け取ります。

## フォルダ構成と章

| 章 | フォルダ | 内容 |
|---|---|---|
| 1 | `operating_mode/` | 動作モードの番号 |
| 2 | `esp32_pcnt/` | パルスカウンタ(PCNT)のエンコーダー用設定 |
| 3 | `ah_encoder_esp32/` | エンコーダーから速度[rps]と角度[deg]を計算 |
| 4 | `ah_potentio_esp32/` | ポテンショメーターから角度[deg]を計算 |
| 5 | `ah_motor_driver/` | モータードライバ出力(Cytron:PWM + 方向、IBT-2:RPWM + LPWM) |
| 6 | (削除) | 旧 `ah_motor_driver_ibt-2/`。5章に統合 |
| 7 | `ah_pid_controller/` | 位置型PID・速度型PID・台形プロファイルの計算 |
| 8 | `ah_pid_esp/` | 上記をまとめてモーター1個を制御するタスクと共有変数 |

## 依存関係

```
ah_pid_esp ─┬─→ ah_encoder_esp32 ──→ esp32_pcnt
            ├─→ ah_potentio_esp32
            ├─→ ah_pid_controller
            ├─→ ah_motor_driver
            └─→ operating_mode
```

## 単位(共通)

| 量 | 単位 |
|---|---|
| 角度 | deg |
| 速度 | rps(1秒あたりの回転数) |
| プロファイル最大速度 | deg/s |
| プロファイル最大加速度 | deg/s² |
| 出力 | PWMデューティ(10bit、0〜1023) |
| PID周期 | 10 ms(`init_motor_controller` の引数) |

---

## 1. operating_mode

フォルダ:`operating_mode/`

### 概要

モーター1個ごとの **動作モード** を定義するヘッダです。
PCからコントロールテーブルのアドレス0(`OPERATING_MODE_ADDR`)にこの値を書くと、`ah_pid_esp` のPIDタスクの処理が切り替わります。

| ファイル | 内容 |
|---|---|
| `operating_mode.h` | `enum operating_mode` の定義のみ |

### モード一覧

| 値 | 名前 | 制御対象 | 使う目標値 | PIDタスクで毎周期行う処理(`ah_pid_esp`) |
|---|---|---|---|---|
| 0 | `stop_mode` | なし | なし | PWM=0を出力し、エンコーダー・PIDの内部状態・目標位置・目標速度を0に戻す |
| 1 | `encoder_position_mode` | 角度[deg] | `goal_pos` | エンコーダー角度で、台形プロファイル付き位置型PID |
| 2 | `potentio_position_mode` | 角度[deg] | `goal_pos` | ポテンショメーター角度で、台形プロファイル付き位置型PID |
| 3 | `velocity_mode` | 速度[rps] | `goal_vel` | エンコーダー速度で速度型PID |
| 4 | `pwm_mode` | PWM | `goal_pwm` | 目標PWMをそのまま出力(エンコーダーの計測は続ける) |
| 5 | `air_mode` | デジタル出力 | `air_val` | エア用ピンに `air_val` を出力 |

起動直後は `stop_mode`(0)です。

### モード切替時の挙動

- `stop_mode` の間は、エンコーダーの角度が毎周期0に戻ります。そのため、**停止モードを経由した位置が新しい原点(0°)** になります。
- `stop_mode` の間に `goal_pos` と `goal_vel` を書いても、毎周期0に戻されます。モードを切り替えた後に送ってください。
- `goal_pwm` と `air_val` は `stop_mode` でも0に戻りません。`pwm_mode` に入ると、前回の `goal_pwm` がすぐに出力されます。
- PIDゲインとプロファイル設定(最大速度・最大加速度)は、`stop_mode` でも保持されます。

各モードの処理の詳細は本書の「ah_pid_esp」の章を参照してください。

---

## 2. esp32_pcnt

フォルダ:`esp32_pcnt/`

### 概要

ESP32のパルスカウンタ(PCNT)を、インクリメンタルエンコーダー読み取り用(QEI:直交エンコーダーインターフェース)に設定する関数です。
1逓倍と4逓倍の2種類があります。

| ファイル | 内容 |
|---|---|
| `esp32_pcnt.h` | 関数の宣言(`driver/pcnt.h` をinclude) |
| `esp32_pcnt.cpp` | `qei_setup_x4`、`qei_setup_x1` の実装 |

ESP-IDFの旧PCNTドライバ(`driver/pcnt.h`、`pcnt_unit_config` など)を使っています。Arduino core 2.x 系(ESP-IDF 4.x)が前提です。

### PCNTの基本

PCNTの1チャンネルは「パルス入力(pulse)」と「制御入力(ctrl)」の2本を持ちます。

- パルス入力の **立ち上がり** で `pos_mode`、**立ち下がり** で `neg_mode` の動作をします(増やす / 減らす / 何もしない)。
- 制御入力が **LOW** のとき `lctrl_mode`、**HIGH** のとき `hctrl_mode` を適用します。`KEEP` ならそのまま、`REVERSE` なら増減を逆にします。

### 関数

#### `void qei_setup_x1(pcnt_unit_t pcnt_unit, int gpioA, int gpioB)`

チャンネル0だけを使い、A相の立ち上がりだけを数えます(1回転あたり PPR カウント)。

| 設定 | 値 |
|---|---|
| パルス入力 | A相(`gpioA`) |
| 制御入力 | B相(`gpioB`) |
| `pos_mode`(A↑) | `INC`(+1) |
| `neg_mode`(A↓) | `DIS`(数えない) |
| `lctrl_mode`(B=L) | `REVERSE` |
| `hctrl_mode`(B=H) | `KEEP` |
| 上限 / 下限 | +32767 / −32767 |

その結果、A相が立ち上がった瞬間のB相の状態でカウントの向きが決まります。

| A相の立ち上がり時のB相 | カウント |
|---|---|
| HIGH | +1 |
| LOW | −1 |

設定後、カウンタを一時停止 → 0クリア → 再開します。
イベント割り込み(0、上限、下限)とグリッチフィルタは設定していません。

#### `void qei_setup_x4(pcnt_unit_t pcnt_unit, int gpioA, int gpioB)`

チャンネル0と1を使い、A相・B相の両エッジを数えます(1回転あたり 4×PPR カウント)。

| 設定 | チャンネル0 | チャンネル1 |
|---|---|---|
| パルス入力 | A相 | B相 |
| 制御入力 | B相 | A相 |
| `pos_mode`(↑) | `INC` | `INC` |
| `neg_mode`(↓) | `DEC` | `DEC` |
| `lctrl_mode`(制御=L) | `REVERSE` | `KEEP` |
| `hctrl_mode`(制御=H) | `KEEP` | `REVERSE` |
| 上限 / 下限 | +32767 / −32768 | +32767 / −32768 |

B相がA相より先に変化する向き(A↑ のときB=H)では、4つのエッジすべてが+1になります。逆向き(A相が先行)ではすべて−1になります。`qei_setup_x1` と同じ向きが正です。

| エッジ | 相手相の状態(+方向) | 基本の動作 | 制御による変換 | 結果 |
|---|---|---|---|---|
| A↑ | B=H | +1 | KEEP | +1 |
| B↑ | A=L | +1 | KEEP | +1 |
| A↓ | B=L | −1 | REVERSE | +1 |
| B↓ | A=H | −1 | REVERSE | +1 |

設定後、カウンタを一時停止 → 0クリア → 再開します。

現在、`ah_encoder_esp32` からは `qei_setup_x1` だけが使われています。

### 注意点

- 1つのPCNTユニット(0〜3)には、エンコーダー1つしか割り当てられません。`ah_pid_esp` では motor_id をそのままユニット番号として使っています。
- カウンタは16bitです。`ah_encoder_esp32` は毎周期読み出して0に戻すことで、溢れを防いでいます。

---

## 3. ah_encoder_esp32

フォルダ:`ah_encoder_esp32/`

### 概要

ESP32のパルスカウンタ(PCNT)を使って、インクリメンタルエンコーダー(A相・B相)から **回転速度[rps]** と **積算角度[deg]** を求めるライブラリです。
`update_enc()` を一定周期で呼ぶ前提で作られています。

| ファイル | 内容 |
|---|---|
| `ah_encoder_esp32.h` | `struct encoder` と公開関数の宣言 |
| `ah_encoder_esp32.cpp` | 速度・角度の計算と、PCNTの読み出し |

#### 依存

- `esp32_pcnt.h`(`qei_setup_x1`、PCNTドライバ `driver/pcnt.h`)
- Arduino(`millis()`、`pinMode()`)

### データ構造 `struct encoder`

| メンバ | 型 | 意味 |
|---|---|---|
| `enc_resolution` | int | 1回転あたりのカウント数 $N$(1逓倍で数えたときの値) |
| `enc_pinnum_a` | int | A相のGPIO |
| `enc_pinnum_b` | int | B相のGPIO |
| `PCNT_UNIT` | pcnt_unit_t | 使用するPCNTユニット(0〜3) |
| `pre_count` | int | 前回のカウント値(常に0で使われる) |
| `now_count` | int16_t | 今回読んだカウント値 |
| `pre_time` | unsigned int | 前回 `update_enc` を呼んだ時刻[ms]。0なら初回 |
| `vel` | float | 回転速度[rps] |
| `pos` | float | 積算角度[deg] |

### 計算式

`update_enc()` が呼ばれるたびに、前回からのカウント差分 $\Delta c$ と経過時間 $\Delta t$[s] から、次を計算します。

$$
\Delta c = c_{\text{now}} - c_{\text{pre}} \quad (c_{\text{pre}} = 0)
$$

**回転速度**(1秒あたりの回転数)

$$
v = \frac{\Delta c}{\Delta t \cdot N} \quad [\text{rps}]
$$

**角度の変化量と積算**

$$
\Delta\theta = \frac{\Delta c}{N} \times 360 \quad [\text{deg}], \qquad \theta \leftarrow \theta + \Delta\theta
$$

**経過時間**

$$
\Delta t =
\begin{cases}
0.010 & (\text{初回}: t_{\text{pre}} = 0 \text{、または } \Delta t = 0) \\
\dfrac{t_{\text{now}} - t_{\text{pre}}}{1000} & (\text{それ以外})
\end{cases}
\quad [\text{s}]
$$

カウントを読んだ後に毎回0へクリアするので、$\Delta c$ は「前回の `update_enc` からのカウント数」そのものになります。

**分解能の目安**($N=2048$、周期10ms のとき)

$$
v_{\min} = \frac{1}{0.01 \times 2048} \approx 0.049 \ \text{rps}, \qquad \theta_{\min} = \frac{360}{2048} \approx 0.176 \ \text{deg}
$$

速度は1カウント単位でしか変わらないので、低速では0.049rps刻みの値になります。

### 関数

#### `static float calc_rpm_from_countdiff(int16_t now_count, int16_t pre_count, int enc_resolution, float dt)`

上記の式 $v = \Delta c / (\Delta t \cdot N)$ を計算します。名前は rpm ですが、**戻り値の単位は rps** です。

#### `static float calc_diffdegree(int16_t now_count, int16_t pre_count, int enc_resolution)`

$\Delta\theta = \Delta c / N \times 360$ を計算します。

#### `static float calc_dt(unsigned int now_time, unsigned int pre_time)`

上記の $\Delta t$ を計算します。`millis()` の分解能は1msなので、$\Delta t$ も1ms刻みです。

#### `void update_enc(struct encoder *p)`

1. `now_time = millis()` を取得し、`calc_dt` で $\Delta t$ を求めます。
2. `pcnt_get_counter_value` で、PCNTのカウントを `now_count` に読みます。
3. 速度 $v$ と角度変化 $\Delta\theta$ を計算します。
4. `pre_time = now_time`、`pre_count = 0` とし、`pcnt_counter_clear` でカウンタを0に戻します。
5. `vel = v`、`pos += Δθ` とします。

#### `void reset_enc(encoder *p)`

`pre_count`、`now_count`、`vel`、`pos`、`pre_time` をすべて0にし、PCNTのカウンタもクリアします。
`pre_time = 0` になるので、次の `update_enc` は「初回」として $\Delta t = 0.01$ s で計算されます。

#### `void init_enc(const int pcnt_unit_num, const int enc_pinnum_a, const int enc_pinnum_b, const int enc_resolution, encoder *p)`

1. 分解能とピン番号を構造体に保存します。
2. `pcnt_unit_num`(0〜3)に応じて `PCNT_UNIT_0`〜`PCNT_UNIT_3` を選びます。それ以外の値では `PCNT_UNIT` が設定されません。
3. `reset_enc` で状態を0にします。
4. A相・B相のピンを `INPUT_PULLUP` にします。
5. `qei_setup_x1` で、1逓倍(A相の立ち上がりだけを数える)のカウンタを設定します。

### 使い方の注意

- `update_enc` は **50ms以内の周期で** 呼んでください(元コメントより)。PCNTのカウンタは ±32767 で頭打ちになるため、周期が長いと高速回転時に溢れます。
- 1逓倍なので、`enc_resolution` には「1回転あたりのA相パルス数(PPR)」を入れます。4逓倍のカウント数を入れると、速度・角度が1/4になります。
- 正転方向は、A相の立ち上がり時のB相の状態で決まります(本書の「esp32_pcnt」の章を参照)。モーターの回転方向設定(`motor_rot_dir`)を変えても、エンコーダーの符号は変わりません。PWMの正方向とエンコーダーの正方向が一致するように配線してください。
- カウンタを「読む」から「クリアする」までの間に来たパルスは数えられません。高速回転では、角度が少しずつずれる原因になります。

---

## 4. ah_potentio_esp32

フォルダ:`ah_potentio_esp32/`

### 概要

ESP32のADC1でポテンショメーターの電圧を読み、**角度[deg]** に換算するライブラリです。
`ah_pid_esp` の `potentio_position_mode`(ポテンショメーターによる位置制御)で使われます。

| ファイル | 内容 |
|---|---|
| `ah_potentio_esp32.h` | `init_potentio`、`read_potentio` の宣言(`driver/adc.h` をinclude) |
| `ah_potentio_esp32.cpp` | ADC設定、平均化フィルタ、角度換算 |

ESP-IDFの旧ADCドライバ(`adc1_get_raw` など)を使っています。Arduino core 2.x 系が前提です。

### ピン

ポテンショをつないだGPIOは、ライブラリには書かず、`main.cpp` の `MOTOR_CONFIG` の `potentio` で指定します(8章)。GPIOから、Arduinoの `digitalPinToAnalogChannel` でADC1のチャンネルを求めます。ADC1のピン(GPIO32〜39)を使ってください。

`dc_motor_ctrl` の例では、以前と同じく次のピンです。

| motor_id | GPIO | ADC1チャンネル |
|---|---|---|
| 0 | 35 | 7 |
| 1 | 34 | 6 |
| 2 | 36 | 0 |
| 3 | 37 | 1 |

GPIO37は、一般的なESP32開発ボード(WROOM-32)では外に出ていません。

### 計算式

#### 平均化(最大値・最小値を除いた平均)

ADCを64回続けて読み、その中の最大値と最小値を1つずつ除いて、残り62個を平均します。

$$
\bar{a} = \left\lfloor \frac{\sum_{i=1}^{64} a_i - \max_i a_i - \min_i a_i}{62} \right\rfloor
$$

除算は整数の除算(切り捨て)です。突発的なノイズ(スパイク)の影響を減らす、簡易的なトリム平均です。

#### 角度への換算

12bit(0〜4095)の値を、0〜3600度に比例換算します。

$$
\theta = \frac{\bar{a} \times 3600}{4096} \quad [\text{deg}]
$$

フルスケール(4096)を3600度(10回転)とみなしています。10回転型のポテンショメーター(多回転ポテンショ)を想定した換算です。
1LSBあたりの角度は $3600/4096 \approx 0.88$ 度です。

### 関数

#### `void init_potentio(int pin)`

1. `adc1_config_width(ADC_WIDTH_BIT_12)` で、ADC1を12bitにします。
2. `adc1_config_channel_atten(…, ADC_ATTEN_DB_11)` で、そのチャンネルの減衰を11dBにします。入力範囲が電源電圧近くまで広がります。

#### `float calc_degree_from_potentio(int potentio_value)`

上記の換算式で、ADC値を角度にします。`potentio_value * 3600` を整数で計算してから `4096.0` で割ります。

#### `float read_potentio(int pin)`

1. `adc1_get_raw` を64回呼び、合計・最小値・最大値を求めます。
2. 合計から最小値と最大値を引き、62で割ります(整数)。
3. `calc_degree_from_potentio` で角度にして返します。

### 注意点

- 64回の読み出しを毎回行うので、`read_potentio` 1回にある程度の時間がかかります(ADC1回あたり数十µs程度)。PID周期(10ms)の中で呼ばれます。
- ESP32のADCは、両端(0V付近・電源電圧付近)で直線性が悪くなります。ポテンショメーターの可動範囲の端は、精度が落ちます。
- 角度の0点はポテンショメーターの取り付け位置で決まります。エンコーダーと違い、停止モードで0に戻ることはありません。
- `init_potentio` は `init_motor_controller` から、`MOTOR_CONFIG` の `potentio` が0以上のモーターに対してだけ呼ばれます。

---

## 5. ah_motor_driver

フォルダ:`ah_motor_driver/`

### 概要

符号付きのPWM値を、モータードライバの2本のピンに出力するライブラリです。2種類のドライバに対応し、**モーターごとに選べます**(1枚のESP32で混在できる)。

| 種類 | 定数 | ピンA(`pin_a`) | ピンB(`pin_b`) |
|---|---|---|---|
| Cytron(MD10Cなど) | `DRIVER_CYTRON` | PWM | 方向(DIR) |
| IBT-2(BTS7960) | `DRIVER_IBT2` | RPWM(正転のPWM) | LPWM(逆転のPWM) |

どちらも1モーターあたりピンは2本です。IBT-2のR_EN・L_ENは、電源に直結して使う前提です(ESP32からは制御しない)。

| ファイル | 内容 |
|---|---|
| `ah_motor_output.h` / `.cpp` | 符号付きPWMから2本のピンの値を求める計算(`calc_motor_output`)。Arduinoに依存しないので、PCでテストできる |
| `ah_motor_driver.h` / `.cpp` | LEDCの設定と出力 |

ArduinoのLEDC API(`ledcSetup`、`ledcAttachPin`、`ledcWrite`)を使っています。この書き方は Arduino core 2.x 系のもので、3.x 系では関数名が変わっています。

### データ構造 `struct motor_driver`

| メンバ | 意味 |
|---|---|
| `type` | `DRIVER_CYTRON` または `DRIVER_IBT2` |
| `pin_a`、`pin_b` | ピンのGPIO(上の表) |
| `channel_a` | ピンAのLEDCチャンネル |
| `channel_b` | ピンBのLEDCチャンネル(IBT-2のときだけ使う)。`channel_a + 8` |
| `motor_rot_dir` | 回転方向の設定(0:通常、1:反転)。初期値0 |

### PWMの設定

| 項目 | 値 |
|---|---|
| 周波数 | 20 kHz(可聴域より上。BTS7960の上限25 kHz以下) |
| 分解能 | 10 bit(デューティ 0〜1023) |
| LEDCチャンネル | `ah_pid_esp` からは、モーター番号 k に対してチャンネル k(と、IBT-2なら k+8)。4モーターがすべてIBT-2でも8チャンネルで、ESP32の16チャンネルに収まる |

### 計算 `calc_motor_output(driver_type, pwm, rot_dir)`

回転方向が反転(`rot_dir = 1`)なら、先に $u = -\text{pwm}$ とします。そのあと、ドライバの種類に応じて2本のピンの値を求めます。デューティは0〜1023に制限します。

| $u$ | Cytron:ピンA(PWM)| Cytron:ピンB(DIR)| IBT-2:ピンA(RPWM)| IBT-2:ピンB(LPWM)|
|---|---|---|---|---|
| $u > 0$ | $u$ | 0 | $u$ | 0 |
| $u < 0$ | $-u$ | 1 | 0 | $-u$ |
| $u = 0$ | 0 | 0 | 0 | 0 |

Cytronの出力は、以前の `write_to_motor` とまったく同じです(`tests/dc_pid` で、−1000〜1000の範囲と両方の回転方向で一致することを確かめています)。違いは、デューティを1023で制限するようにしたことだけです(以前は、PWMモードで1023を超える値を送るとそのまま `ledcWrite` に渡っていました)。

### 関数

#### `void init_motor(const int type, const int pin_a, const int pin_b, const int channel, struct motor_driver *driver)`

1. 種類・ピン・チャンネル(`channel_a = channel`、`channel_b = channel + 8`)を保存し、`motor_rot_dir = 0` にします。
2. 2本のピンを出力にし、ピンAをLEDCチャンネル `channel_a`(20 kHz・10 bit)につないで、デューティ0にします。
3. IBT-2なら、ピンBもLEDCチャンネル `channel_b` につないでデューティ0にします。Cytronなら、ピンB(方向)をLOWにします。

#### `void write_to_motor(int pwm, struct motor_driver *driver)`

`calc_motor_output` で2本のピンの値を求め、ピンAに `ledcWrite` します。ピンBは、IBT-2なら `ledcWrite`、Cytronなら `digitalWrite` で出力します。

### 注意点

- **止まり方がドライバで違う**:IBT-2は、RPWM・LPWMがどちらも0だと、モーターの端子を短絡したブレーキになります。不感帯も違うので、ゲインはドライバごとに(ゲイン調整ツールで)調整してください。
- **電源投入時**:R_EN・L_ENを電源に直結すると、ESP32がピンを初期化するまでの間(ピンが入力のまま)の信号しだいで、モーターが動くことがあります。RPWM・LPWMに10 kΩ程度のプルダウン抵抗を付けてください(基板に付いていれば不要)。IBT-2には、GPIO12(起動時の設定に使う)とGPIO14(起動時に信号が出ることがある)を使わないのが安全です。
- **信号の電圧**:IBT-2の基板は、入力のバッファICを5 Vで動かしているものが多く、ESP32の3.3 V出力はHIGHと認識される電圧の下限付近です。動かないときや不安定なときは、レベル変換を入れてください。
- `motor_rot_dir` を変えると、モーターの回転方向だけが反転します。エンコーダーの符号は変わらないので、モーターの線を逆につないだときに、エンコーダーと向きを合わせるために使います(`tests/system` の「CytronとIBT-2の混在」で、線が逆のモーターを回転方向の設定で正しく動かせることを確かめています)。

---

## 6. (削除)ah_motor_driver_ibt-2

以前は、中身が空のIBT-2用フォルダがありました。IBT-2の出力は5章の `ah_motor_driver` に統合したので、このフォルダは削除しました。

---

## 7. ah_pid_controller

フォルダ:`ah_pid_controller/`

### 概要

PIDの計算だけを行うライブラリです(ハードウェアには触りません)。次の3つを提供します。

1. **位置型PID**(位置制御用):出力そのものを毎回計算する
2. **速度型PID**(速度制御用):出力の増分を計算して、前回の出力に足す
3. **台形速度プロファイル**:目標位置へ急に飛ばず、最大速度・最大加速度を守って滑らかに近づく目標軌道を作る

`ah_pid_esp` から、PID周期(10ms)ごとに呼ばれます。

| ファイル | 内容 |
|---|---|
| `ah_pid_controller.h` | 構造体2つと関数の宣言 |
| `ah_pid_controller.cpp` | 計算の実装 |

### 記号

| 記号 | 意味 | 単位(位置制御) | 単位(速度制御) |
|---|---|---|---|
| $r_k$ | 目標値 | deg | rps |
| $y_k$ | 現在値 | deg | rps |
| $e_k = r_k - y_k$ | 偏差 | deg | rps |
| $\Delta t$ | 周期 | s | s |
| $K_p, K_i, K_d$ | ゲイン | – | – |
| $u_k$ | 出力(PWM) | – | – |
| $U_{\max}$ | 出力上限 `max_output_pwm` | – | – |
| $I_{\max}$ | I項の上限 `max_i_value` | – | – |

$\mathrm{sat}(x, L) = \min(\max(x, -L), L)$ は、$\pm L$ でのクリップを表します。
$\mathrm{trunc}(x)$ は、0方向への切り捨て(C++の `int()` 変換)を表します。

### データ構造

#### `struct pos_pid_controller`(位置型PID + プロファイル)

| メンバ | 種類 | 意味 |
|---|---|---|
| `kp`, `ki`, `kd` | 設定 | ゲイン |
| `max_output_pwm` | 設定 | 出力上限 $U_{\max}$ |
| `max_i_value` | 設定 | I項の上限 $I_{\max}$ |
| `max_vel` | 設定 | プロファイル最大速度 $V_{\max}$ [deg/s] |
| `max_acc` | 設定 | プロファイル最大加速度 $A_{\max}$ [deg/s²] |
| `pre_time` | 内部状態 | 前回の実行時刻[ms](0なら初回)。`ah_pid_esp` が使う |
| `pre_error` | 内部状態 | 前回の偏差 $e_{k-1}$ |
| `pre_i_value` | 内部状態 | 前回のI項 $I_{k-1}$ |
| `v_state` | 内部状態 | プロファイルの現在速度 $v$ [deg/s] |
| `current_smooth_target` | 内部状態 | プロファイルが作った現在の目標位置 $s$ [deg] |
| `pre_pos_pid` | 内部状態 | 前回の出力(デバッグ用) |

#### `struct vel_pid_controller`(速度型PID)

| メンバ | 種類 | 意味 |
|---|---|---|
| `kp`, `ki`, `kd` | 設定 | ゲイン |
| `max_output_pwm` | 設定 | 出力上限 $U_{\max}$ |
| `pre_time` | 内部状態 | 前回の実行時刻[ms] |
| `pre_error` | 内部状態 | 前回の偏差 $e_{k-1}$ |
| `pre_pre_error` | 内部状態 | 前々回の偏差 $e_{k-2}$ |
| `pre_target` | 内部状態 | 前回の目標速度 $r_{k-1}$(P項の重み $b$ に使う) |
| `pre_vel_pid` | 内部状態 | 前回の出力 $u_{k-1}$(小数のまま保持) |

「設定」は `init_*` でだけ初期化され、`reset_*` では変わりません。「内部状態」は `reset_*` で0に戻ります。

### 位置型PID

#### 計算式

$$
\begin{aligned}
P_k &= K_p\, e_k \\
I_k &= \mathrm{sat}\!\left(I_{k-1} + K_i\, e_k\, \Delta t,\; I_{\max}\right) \\
D_k &= K_d\, \frac{e_k - e_{k-1}}{\Delta t} \\
u_k &= \mathrm{sat}\!\left(\mathrm{trunc}(P_k + I_k + D_k),\; U_{\max}\right)
\end{aligned}
$$

- I項は、積算した後に $\pm I_{\max}$ でクリップします(アンチワインドアップ)。$I_{\max}$ はゲインを掛けた後の値、つまり出力(PWM)と同じ単位です。
- D項は偏差の差分です(目標値の変化も含む)。プロファイルで目標が滑らかに動くので、目標の急変による「微分キック」は起きにくくなっています。
- リセット直後の1回目は $e_{k-1} = 0$ なので、$D = K_d\, e_k / \Delta t$ になります。

#### 関数

| 関数 | 処理 |
|---|---|
| `init_pos_pid(kp, ki, kd, max_output_pwm, max_i_value, p)` | ゲインと上限を設定し、`max_vel = max_acc = 0` にして、`reset_pos_pid` を呼ぶ |
| `calc_pos_p(target, current, kp)` | $P = K_p (r - y)$ を返す |
| `calc_pos_i(target, current, dt, pre_i_value, ki, max_i_value)` | $\mathrm{sat}(I_{k-1} + K_i e \Delta t, I_{\max})$ を返す |
| `calc_pos_d(target, current, dt, pre_error, kd)` | $K_d (e - e_{k-1}) / \Delta t$ を返す |
| `calc_pos_pid(target, current, dt, p)` | 上の3つを足して整数にし、$\pm U_{\max}$ でクリップする。`pre_error = e`、`pre_i_value = I`、`pre_pos_pid = u` を保存して $u$ を返す |
| `reset_pos_pid(p)` | 内部状態(`pre_time`, `pre_error`, `pre_i_value`, `pre_pos_pid`, `current_smooth_target`, `v_state`)を0にする。ゲイン・上限・`max_vel`・`max_acc` は保持する |

### 速度型PID(増分型)

#### 計算式

前回の出力に、増分 $\Delta u_k$ を足していく形です。

$$
\begin{aligned}
\Delta u_k &= \underbrace{K_p\,(e_k - e_{k-1})}_{\text{P}} + \underbrace{K_i\, e_k\, \Delta t}_{\text{I}} + \underbrace{K_d\,(e_k - 2e_{k-1} + e_{k-2})}_{\text{D}} \\
u_k &= \mathrm{sat}\!\left(u_{k-1} + \Delta u_k,\; U_{\max}\right) \\
\text{PWM}_k &= \mathrm{round}(u_k)
\end{aligned}
$$

位置型PIDを差分した形です。

$$
u_k - u_{k-1} = K_p (e_k - e_{k-1}) + K_i e_k \Delta t + K_d \big[(e_k - e_{k-1}) - (e_{k-1} - e_{k-2})\big]
$$

ただし、P項とD項は $\Delta t$ で割っていません。周期が一定(10ms)であることを前提に、$\Delta t$ の分をゲインに含めた形です。

- 出力そのものを $\pm U_{\max}$ でクリップするので、I項の積算もそこで止まります(増分型は構造的にワインドアップしにくい)。
- 目標速度で安定しているとき($e_k \approx 0$)は、増分が0になり、出力が保たれます。

#### 関数

| 関数 | 処理 |
|---|---|
| `init_vel_pid(kp, ki, kd, max_output_pwm, p)` | ゲインと上限を設定し、`reset_vel_pid` を呼ぶ |
| `calc_vel_p(error, pre_error, kp)` | $K_p (e_k - e_{k-1})$ を返す |
| `calc_vel_i(error, dt, ki)` | $K_i e_k \Delta t$ を返す |
| `calc_vel_d(error, pre_error, pre_pre_error, kd)` | $K_d (e_k - 2e_{k-1} + e_{k-2})$ を返す |
| `calc_vel_pid(target, current, dt, p)` | 上の3つを前回出力(小数)に足して $\pm U_{\max}$ でクリップする。`pre_pre_error ← pre_error`、`pre_error ← e`、`pre_vel_pid ← u` と更新し、$u$ を四捨五入した整数を返す |
| `reset_vel_pid(p)` | `pre_time`, `pre_error`, `pre_pre_error`, `pre_vel_pid` を0にする |

#### 出力を小数のまま持つ理由

以前は $u_k = \mathrm{sat}(u_{k-1} + \mathrm{trunc}(\Delta u_k), U_{\max})$ のように、**増分を毎周期整数に切り捨てていました**。$|\Delta u_k| < 1$ の増分は毎回0になるので、偏差が小さいときにI項が積み上がらず、

$$e_{\text{floor}} = \frac{1}{K_i \Delta t}$$

より小さい偏差が残っていました(例:$K_i = 4000$、$\Delta t = 0.01$ s で 0.025 rps)。

今は $u_k$ を `float` のまま `pre_vel_pid` に保持し、モーターに出すときだけ四捨五入します。小さい増分も積み上がるので、定常偏差は0に近づきます。`tests/dc_pid/run.sh` で、以前は0.195 rps残っていた条件($K_i = 500$)でも偏差が0になることを確かめています。

関数の引数・戻り値(`int` のPWM)は変えていないので、呼び出し側(`ah_pid_esp`)はそのままです。

### 台形速度プロファイル

#### 目的

目標位置 $g$(PCからの指令)に対して、PIDに渡す目標を **一気に** $g$ にせず、
最大速度 $V_{\max}$・最大加速度 $A_{\max}$ を守って滑らかに近づく軌道 $s$ を作ります。
速度は「加速 → 等速 → 減速」の台形になります。

#### 1周期の計算(`calc_profile_vel`)

入力:目標 $g$、現在の軌道位置 $s$、軌道速度 $v$、$V_{\max}$、$A_{\max}$、$\Delta t$

**手順0:プロファイル未設定**

$V_{\max} \le 0$ または $A_{\max} \le 0$ のときは、軌道を作らず $v = 0$ にして $g$ をそのまま返します(ステップ入力と同じ)。

**手順1:残り距離**

$$
d = g - s
$$

**手順2:到着判定**

$$
|d| < 20 \ \text{deg} \;\Rightarrow\; v = 0,\ s = g \ \text{として終了}
$$

残り20度未満になったら、目標に吸着させます。目標付近で軌道が行ったり来たりする(微振動)のを防ぐためです。
そのため、軌道の最後の20度未満は1周期で一気に進みます。

**手順3:制動距離**

今の速度から最大加速度で減速したとき、止まるまでに進む距離です。

$$
d_{\text{stop}} = \frac{v^2}{2 A_{\max}}
$$

**手順4:速度の更新**

| 条件 | 速度の更新 | 意味 |
|---|---|---|
| $d > 0$ かつ $d > d_{\text{stop}}$ | $v \leftarrow v + A_{\max} \Delta t$ | 正方向に加速 |
| $d > 0$ かつ $d \le d_{\text{stop}}$ | $v \leftarrow v - A_{\max} \Delta t$ | 減速 |
| $d < 0$ かつ $\lvert d \rvert > d_{\text{stop}}$ | $v \leftarrow v - A_{\max} \Delta t$ | 負方向に加速 |
| $d < 0$ かつ $\lvert d \rvert \le d_{\text{stop}}$ | $v \leftarrow v + A_{\max} \Delta t$ | 減速 |

**手順5:速度制限**

$$
v \leftarrow \mathrm{sat}(v, V_{\max})
$$

**手順6:軌道位置の更新**

$$
s \leftarrow s + v\, \Delta t
$$

新しい $s$ を返します。

#### 計算例

$V_{\max} = 360$ deg/s、$A_{\max} = 720$ deg/s²、$g = 1000$ deg、$s_0 = 0$ の場合:

| 区間 | 時間 | 移動量 |
|---|---|---|
| 加速 | $V_{\max}/A_{\max} = 0.5$ s | $\tfrac{1}{2} A_{\max} t^2 = 90$ deg |
| 等速 | 約 2.3 s | 約 820 deg |
| 減速 | 約 0.5 s | 約 90 deg(最後の20deg未満は吸着) |

全体で約3.3〜3.5秒で1000度に到着します。

#### 関数

| 関数 | 処理 |
|---|---|
| `calc_profile_vel(pc_goal, current_smooth_target, v_state, max_vel, max_acc, dt)` | 上記の手順0〜6を1周期分計算し、新しい軌道位置を返す。`*v_state` を更新する |
| `update_profile_vel(pc_goal, dt, pos_pid)` | `pos_pid->current_smooth_target` と `pos_pid->v_state` を使って `calc_profile_vel` を呼び、結果を `current_smooth_target` に保存する |

### 前送り(フィードフォワード)

#### 目的

PIDは「ずれてから直す」制御です。前送りは、目標の動きに必要な出力をモデルから先に計算して出しておき、PIDには残りのずれだけを直させます。DCモーター版の位置制御は、位置PIDの出力をそのままPWMにする形なので、前送りがないと「プロファイルについていくのに必要なPWM」を偏差で作るしかなく、動いている間の遅れと、止まるときのオーバーシュートの原因になっていました。

#### 式

摩擦(不感帯)の補償は入れていません。目標速度の符号が変わるたびにPWMが跳ね、止まる付近で敏感になりやすいためです。摩擦のぶんは、位置PIDのI項が受け持ちます。

モーターの速度を、PWM $u$ からのむだ時間+一次遅れ $\omega = \frac{K}{Ts+1}u$ とみなし、これを逆に解きます。

$$
u_{ff} = k_v\, v_{ref} + k_a\, a_{ref},\qquad
k_v = \frac{1}{K},\quad k_a = \frac{T}{K}
$$

| 記号 | メンバ | 単位 | 意味 |
|---|---|---|---|
| $k_v$ | `vel_gain` | PWM/rps | 速度を保つのに要るPWM |
| $k_a$ | `acc_gain` | PWM/(rps/s) | 加速に要るPWM |
| – | `pre_v_ref` | rps | 前回の目標速度(加速度を求めるため) |

$K$、$T$ は `tools/pid_tuner` がステップ応答から求め、`set_ff_gain` で送ります(`docs/spec/pid_tuner.md`)。**2つとも0なら、前送りのない以前の動きとまったく同じです**(`tests/dc_pid` で、出力が1周期ずつ一致することを確かめています)。

#### 位置制御 `calc_pos_control(goal, current, dt, p, ff)`

1. `update_profile_vel` でプロファイルを1周期進め、軌道位置 $s_k$ とプロファイルの速度 $v_k$ [deg/s] を得ます。
2. $v_{ref} = v_k / 360$ [rps]、$a_{ref} = (v_{ref} - v_{ref,\text{prev}})/\Delta t$ とし、$a_{ref}$ を $\pm A_{\max}/360$ で制限します(プロファイルの最後で速度が0に飛ぶときの、加速度の大きな値を抑えるため)。
3. $u = \mathrm{sat}\left(\mathrm{trunc}(P + I + D + u_{ff}),\ U_{\max}\right)$ を返します(`calc_pos_pid_ff`)。

プロファイルを使わない(`max_vel` か `max_acc` が0)ときは $v_{ref} = 0$ なので、前送りは0になります。

#### 速度制御 `calc_vel_control(goal, current, dt, p, ff)`

$v_{ref} = $ 目標速度、$a_{ref} = 0$ として $u_{ff}$ を求め、速度型PIDに足します(`calc_vel_pid_ff`)。

$$
\begin{aligned}
\Delta u_k &= K_p\big[(e_k - e_{k-1}) - (1-b)(r_k - r_{k-1})\big] + K_i e_k \Delta t + K_d(e_k - 2e_{k-1} + e_{k-2}) \\
u_k &= \mathrm{sat}\left(u^{\text{PID}}_{k-1} + \Delta u_k + u_{ff,k},\ U_{\max}\right),\qquad u^{\text{PID}}_k = u_k - u_{ff,k}
\end{aligned}
$$

- $b$(`p_weight`)は、P項を目標の変化にどれだけ効かせるかの重みです。前送りがある($k_v \ne 0$)ときは $b = 0$、ないときは $b = 1$(以前と同じ)にします。前送りが目標の変化に必要なPWMをすでに出しているので、P項まで目標の変化に反応すると、二重に押してオーバーシュートするためです。P項は測定値の変化には今までどおり効くので、外乱への強さは変わりません。
- 前回の出力は、前送りを除いたPID分 $u^{\text{PID}}$ だけを持ちます。出力が飽和したときは、飽和した分がPID分から差し引かれるので、積分がたまり続けません。

#### 関数

| 関数 | 処理 |
|---|---|
| `init_feedforward(vel_gain, acc_gain, ff)` | 係数を設定し、`reset_feedforward` を呼ぶ |
| `reset_feedforward(ff)` | `pre_v_ref` を0にする |
| `calc_feedforward(v_ref, a_ref, ff)` | $u_{ff}$ を返す |
| `calc_pos_pid_ff(target, current, ff, dt, p)` | 前送りを足した位置型PID。`calc_pos_pid` は $u_{ff}=0$ で呼ぶ |
| `calc_vel_pid_ff(target, current, ff, p_weight, dt, p)` | 前送りを足した速度型PID。`calc_vel_pid` は $u_{ff}=0$、$b=1$ で呼ぶ |
| `calc_pos_control(goal, current, dt, p, ff)` | プロファイル+前送り+位置PIDを1周期分 |
| `calc_vel_control(goal, current, dt, p, ff)` | 前送り+速度PIDを1周期分 |

### 範囲制限(ポテンショ・エンコーダー共通)

ポテンショメーターは回せる範囲の端を超えると壊れ、アームなどの機構も動ける範囲を超えると壊れます。そこで、角度の範囲 $[\theta_{\min}, \theta_{\max}]$ を決め、端に達したら **さらに進む向きの出力だけ** を0にします。戻る向きの出力はそのまま出せるので、端で止まったあとも、逆向きの指令で戻せます。

$$
u' = \begin{cases} 0 & (\theta \ge \theta_{\max} \text{ かつ } u > 0) \\ 0 & (\theta \le \theta_{\min} \text{ かつ } u < 0) \\ u & (\text{それ以外}) \end{cases}
$$

正の出力で角度が増える向き(位置制御が正しく働く向き)であることが前提です。同じ関数を、ポテンショの角度(`ah_pid_esp`)、エンコーダーの角度(`ah_pid_esp`)、DJIの出力軸の角度(`ah_dji_motor`)のそれぞれで使います。

| 関数 | 処理 |
|---|---|
| `limit_output_by_range(output, angle, min_angle, max_angle)` | 上の式で出力を制限する |
| `clamp_goal_to_range(goal, min_angle, max_angle)` | 目標角度を範囲に収める |
| `hold_goal_until_set(goal, current, goal_set)` | `*goal_set` が0(まだ目標が来ていない)なら、今の角度 `current` を返して `*goal_set` を1にする。1ならそのまま `goal` を返す |

### 注意点

- ヘッダの `calc_profile_vel` の宣言は、以前は第2引数が `float *` になっていて定義と食い違っていました。`ah_dji_motor` から使うために、定義に合わせて `float` に直しました(動作は変わりません)。
- 到着判定のしきい値20は、単位が「度」であることを前提とした固定値です。
- 出力の整数化は0方向への切り捨てです。正負で対称に切り捨てられます。

---

## 8. ah_pid_esp

フォルダ:`ah_pid_esp/`

### 概要

1個のモーターの制御をまとめて管理するライブラリです。モーターごとにFreeRTOSタスクを1つ起動し、一定周期で動作モードに応じた制御(位置・速度・PWM・エア・停止)を実行します。

通信ライブラリ(`ah_esp32_can` など)とは、`struct motor_controller` の **共有変数** を介してやり取りします。

```
 通信タスク(CAN受信)                     PIDタスク(モーターごと, 10ms周期)
 ─────────────────                     ──────────────────────────────
 set_mode / set_pos / set_vel …  ──→   operating_mode, goal_pos, goal_vel …を読む
                                        ↓
                                        エンコーダー/ポテンショ更新 → PID → PWM出力
                                        ↓
 get_current_pos / get_current_vel ←──  ENC.pos, ENC.vel
```

| ファイル | 内容 |
|---|---|
| `ah_pid_esp.h` | `struct motor_controller` と公開関数の宣言 |
| `ah_pid_esp.cpp` | 各モードの1周期分の処理、セッター/ゲッター、PIDタスク(ピンは持たない) |
| `readme.md` | 設計メモ(既存) |

#### 依存

| ライブラリ | 使う機能 |
|---|---|
| `ah_encoder_esp32` | `init_enc`, `update_enc`, `reset_enc` |
| `ah_potentio_esp32` | `init_potentio`, `read_potentio` |
| `ah_pid_controller` | 位置型PID・速度型PID・台形プロファイル |
| `ah_motor_driver` | `init_motor`, `write_to_motor` |
| `operating_mode` | モード番号 |
| FreeRTOS | タスク、ミューテックス、`vTaskDelayUntil` |

### ピンとドライバの設定 `struct motor_config`

ピンとドライバの種類は、ライブラリには書かず、`main.cpp` で `struct motor_config` の配列として指定します。基板やドライバが変わっても、ライブラリは書き換えません。

| メンバ | 意味 |
|---|---|
| `driver` | `DRIVER_CYTRON` または `DRIVER_IBT2`(5章) |
| `pwm_a`、`pwm_b` | ドライバの2本のピン。Cytronは PWM・DIR、IBT-2は RPWM・LPWM |
| `enc_a`、`enc_b` | エンコーダーのA相・B相 |
| `potentio` | ポテンショのGPIO(ADC1のピン)。使わないなら −1 |
| `air` | エアの出力ピン。使わないなら −1。Cytronなら方向ピンと共用できる。IBT-2のPWMピンと同じにしたときは、エアモードでも何もしない |

`dc_motor_ctrl` の例(以前と同じピン、4台ともCytron):

| motor_id | `driver` | `pwm_a` | `pwm_b` | `enc_a` | `enc_b` | `potentio` | `air` |
|---|---|---|---|---|---|---|---|
| 0 | Cytron | 32 | 33 | 23 | 19 | 35 | 33 |
| 1 | Cytron | 26 | 25 | 18 | 17 | 34 | 25 |
| 2 | Cytron | 27 | 14 | 16 | 21 | 36 | 14 |
| 3 | Cytron | 12 | 13 | 2 | 15 | 37 | 13 |

- チャンネル番号はライブラリが motor_id から決めます。LEDCはチャンネル motor_id(IBT-2ならさらに motor_id+8)、PCNTはユニット motor_id です。番号がぶつかる間違いを防ぐため、`main.cpp` では指定しません。
- GPIO12、2、15はESP32のストラッピングピンです。起動時の外部回路の状態によっては、起動に失敗することがあります。IBT-2には、GPIO12とGPIO14を使わないのが安全です(5章の注意点)。

### データ構造 `struct motor_controller`

| メンバ | 型 | 意味 |
|---|---|---|
| `ENC` | `encoder` | エンコーダーの状態(現在角度 `pos`[deg]、速度 `vel`[rps]) |
| `POS_PID` | `pos_pid_controller` | 位置型PIDとプロファイル |
| `VEL_PID` | `vel_pid_controller` | 速度型PID |
| `FF` | `struct feedforward` | 前送りの係数(初期値0) |
| `DRIVER` | `motor_driver` | PWM出力先と回転方向設定 |
| `config` | `struct motor_config` | 初期化で渡されたピンとドライバの設定のコピー |
| `mutex` | `SemaphoreHandle_t` | 共有変数を守るミューテックス |
| `pid_period` | int | PID周期[ms] |
| `motor_id` | int | 0〜3 |
| `init_flag` | uint8_t | 未使用 |
| `operating_mode` | uint8_t | 動作モード(`operating_mode.h`) |
| `goal_pos` | float | 目標角度[deg] |
| `goal_vel` | float | 目標速度[rps] |
| `current_pos` | float | 未使用(現在値は `ENC.pos` を使う) |
| `current_vel` | float | 未使用(現在値は `ENC.vel` を使う) |
| `goal_pwm` | int32_t | 目標PWM |
| `air_val` | uint8_t | エア出力値(0/1) |
| `pot_limit_min`、`pot_limit_max` | float | ポテンショの範囲制限[deg]。`pot_limit_max > pot_limit_min` のときだけ有効(初期値はどちらも0で無効) |
| `pot_angle` | float | 最後に読んだポテンショの角度[deg] |
| `enc_limit_min`、`enc_limit_max` | float | エンコーダーの範囲制限[deg](停止した位置が0)。`enc_limit_max > enc_limit_min` のときだけ有効。初期値は0で無効、**停止モードで0に戻る(解除される)** |
| `goal_pos_set` | uint8_t | 停止モードのあと、PCから目標角度が送られたか(`set_pos` で1、停止モードで0) |

### 初期化 `init_motor_controller`

```c
void init_motor_controller(const int max_output_pwm, const int max_i_value, const int enc_resolution,
                           const unsigned int pid_period, const int motor_id, const struct motor_config *config,
                           struct motor_controller *ctrl);
```

1. `pid_period`、`motor_id`、`config`(のコピー)を保存します。
2. 共有変数(`operating_mode`, `goal_pos`, `goal_vel`, `goal_pwm`, `current_pos`, `current_vel`)を0にします。起動直後は停止モードです。
3. 位置型PIDを、ゲイン0、出力上限 `max_output_pwm`、I項上限 `max_i_value` で初期化します。
4. 速度型PIDを、ゲイン0、出力上限 `max_output_pwm` で初期化します。前送りの係数も0にします。
5. エンコーダーを、PCNTユニット `motor_id`、ピン `config->enc_a`・`enc_b`、分解能 `enc_resolution` で初期化します。
6. `config->potentio` が0以上なら、ポテンショメーターのADCを初期化します。
7. モータードライバを、種類 `config->driver`、ピン `config->pwm_a`・`pwm_b`、LEDCチャンネル `motor_id` で初期化します。
8. エアのピンがモーターのピンと別なら、出力にします。
9. ミューテックスを作ります。
10. PIDタスク `run_pid` を、スタック4096、優先度5、コア指定なしで起動します。

ゲインは0で始まるので、PCからゲインを送るまでモーターは動きません(PWMモードを除く)。

### PIDタスク `run_pid`

`pid_period` [ms] ごとに、次を繰り返します。

1. `ctrl->operating_mode` を読みます(ミューテックスは取りません)。
2. `run_pid_by_operating` で、そのモードの処理を1周期分実行します。
3. `vTaskDelayUntil` で、次の周期まで待ちます。処理時間に関係なく、一定周期で実行されます。

### モードごとの処理 `run_pid_by_operating`

1. **ポテンショを読む**:範囲制限が有効なとき、またはポテンショ位置制御のとき、`read_potentio` で角度を読み、`pot_angle` に保存します(範囲制限が有効なら、どのモードでも毎周期読みます)。
2. **エアと停止**:エアモードならエアを出力し、停止モードなら下記の処理をして終わります。
3. **モードごとの出力**:`calc_mode_output` で、モードに応じたPWM $u$ を計算します。

   | モード | PWMの計算 |
   |---|---|
   | 1 `encoder_position_mode` | エンコーダーの範囲制限が有効なら目標を範囲に収めてから、`run_pid_pos(goal, …)` |
   | 2 `potentio_position_mode` | PCから目標が来ていなければ、今の角度を目標にする(`potentio_goal`)。範囲制限が有効なら目標を範囲に収めてから、`run_pid_pos_with_potentio(goal, pot_angle, …)` |
   | 3 `velocity_mode` | `run_pid_vel(goal_vel, …)` |
   | 4 `pwm_mode` | `update_enc` で計測だけ行い、$u$ = `goal_pwm` |
   | その他 | 何もしない(戻り値 = モード番号) |

4. **範囲制限**:ポテンショの範囲制限が有効なら `limit_output_by_range(u, pot_angle, …)`、エンコーダーの範囲制限が有効なら `limit_output_by_range(u, ENC.pos, …)` で、端に達したときの進む向きの出力を0にします。2つは別々に持っていて、両方有効ならどちらでも止めます。**どのモードでも働きます。**

   ポテンショ位置制御のあいだは `ENC.pos` にポテンショの角度が入るので、ポテンショで位置制御するモーターではポテンショの範囲制限を使ってください(エンコーダーとポテンショを1つのモーターで同時に使わない前提です)。
5. `write_to_motor(u)` で出力します。

各モードの関数(`run_pid_pos` など)は、PWMを計算して返すだけで、出力はしません。出力は必ず4の範囲制限を通ります。

#### ポテンショ位置制御に入った直後の目標

停止モードの間は、目標角度が毎周期0°に戻されます。以前は、ポテンショ位置制御に入ってからPCが目標を送るまでの間、PIDが0°(範囲制限があればその下端)へ向かって動かしていました(シミュレーションでは、目標が0.1秒遅れると7°動いた)。ポテンショの破損につながるので、次のようにしました。

1. 停止モードで `goal_pos_set = 0`、`set_pos` で `goal_pos_set = 1` にする。
2. ポテンショ位置制御の各周期で、`goal_pos_set` が0なら、今のポテンショの角度を `goal_pos` にして `goal_pos_set = 1` にする(ミューテックスを取って行う)。

モードと目標が同じ周期のうちに届いた場合は、PCの目標がそのまま使われます。エンコーダー位置制御は、停止モードでエンコーダーの角度も0になるので、目標0°が「今の位置」と同じになり、この問題は起きません。

#### 停止モードの処理(毎周期)

1. `write_to_motor(0)` で、PWMを0にします。
2. `reset_enc` で、エンコーダーの角度・速度・カウンタを0にします。
3. `reset_pos_pid`、`reset_vel_pid`、`reset_feedforward` で、PIDと前送りの内部状態を0にします(ゲイン、プロファイル設定、前送りの係数は残ります)。
4. `goal_pos = 0`、`goal_vel = 0` にします。

`goal_pwm` と `air_val` は0に戻りません。

### 各制御の1周期分の処理

#### `run_pid_pos`(エンコーダー位置制御)

1. `update_enc` で、エンコーダーの角度 $\theta$ を更新します。
2. 経過時間を求めます。

   $$
   \Delta t = \frac{t_{\text{now}} - t_{\text{pre}}}{1000} \ [\text{s}], \qquad (t_{\text{pre}} = 0 \text{ または } \Delta t = 0 \text{ なら } \Delta t = 0.01)
   $$

3. 初回($t_{\text{pre}} = 0$)のときは、プロファイルの軌道位置を現在角度に合わせます($s = \theta$)。モードに入った瞬間に軌道が飛ばないようにするためです。
4. `calc_pos_control(goal_pos, θ, Δt, POS_PID, FF)` で、台形プロファイルを1周期進めて軌道位置 $s$ を更新し、前送りを足した位置型PIDの出力 $u$ を計算します。PIDの目標は `goal_pos` ではなく **軌道位置 $s$** です。
5. `pre_time` を更新し、$u$ を返します(出力は `run_pid_by_operating` が範囲制限を通してから行います)。

式でまとめると次のとおりです。

$$
s_k = \text{Profile}(g, s_{k-1}, V_{\max}, A_{\max}, \Delta t), \qquad
u_k = \text{PID}_{\text{pos}}(s_k - \theta_k) + u_{ff}(v_k, a_k)
$$

#### `run_pid_pos_with_potentio`(ポテンショ位置制御)

`run_pid_pos` とほぼ同じです。違いは次の点です。

- 現在角度に、`run_pid_by_operating` が読んだポテンショの角度 `pot_angle`(0〜3600 deg)を使います。
- 読んだ角度を `ENC.pos` に上書きします。そのため、このモードでPCが現在角度を読むと、ポテンショの角度が返ります。

#### `run_pid_vel`(エンコーダー速度制御)

1. 経過時間 $\Delta t$ を求めます(初回は0.01s)。
2. `update_enc` で、エンコーダーの速度 $\omega$ [rps] を更新します。
3. `calc_vel_control(goal_vel, ω, Δt, VEL_PID, FF)` で、前送りを足した速度型PIDの出力を計算します。
4. `pre_time` を更新し、出力を返します。

速度制御には台形プロファイルはありません。目標速度はそのまま使われます。

#### `run_pid_cascade_pos`(カスケード位置制御、未使用)

位置PIDの出力を速度PIDの目標にする、2段の制御です。

$$
\omega_{\text{ref}} = \text{PID}_{\text{pos}}(g - \theta), \qquad u = \text{PID}_{\text{vel}}(\omega_{\text{ref}} - \omega)
$$

どのモードからも呼ばれていません。位置PIDの出力(PWMの単位、整数)をそのまま速度目標[rps]として使っているので、単位が合っていません。

### セッター・ゲッター

通信タスクから呼ぶ関数です。どれもミューテックスを取ってから1つの変数を読み書きし、すぐに解放します。

| 関数 | 書き込む先 |
|---|---|
| `set_mode(mode, ctrl)` | `operating_mode` |
| `set_pos(goal_pos, ctrl)` | `goal_pos` [deg] |
| `set_vel(goal_vel, ctrl)` | `goal_vel` [rps] |
| `set_pwm(goal_pwm, ctrl)` | `goal_pwm` |
| `set_air(air_val, ctrl)` | `air_val` |
| `set_pos_p_gain` / `set_pos_i_gain` / `set_pos_d_gain` | `POS_PID.kp` / `ki` / `kd` |
| `set_vel_p_gain` / `set_vel_i_gain` / `set_vel_d_gain` | `VEL_PID.kp` / `ki` / `kd` |
| `set_motor_rot_dir(dir, ctrl)` | `DRIVER.motor_rot_dir` |
| `set_profile_vel(v, ctrl)` | `POS_PID.max_vel` [deg/s] |
| `set_profile_accel(a, ctrl)` | `POS_PID.max_acc` [deg/s²] |
| `set_ff_vel_gain(k, ctrl)` | `FF.vel_gain` [PWM/rps] |
| `set_ff_acc_gain(k, ctrl)` | `FF.acc_gain` [PWM/(rps/s)] |
| `set_pot_limit_min(angle, ctrl)` / `set_pot_limit_max(angle, ctrl)` | `pot_limit_min` / `pot_limit_max` [deg] |
| `set_enc_limit_min(angle, ctrl)` / `set_enc_limit_max(angle, ctrl)` | `enc_limit_min` / `enc_limit_max` [deg](停止モードで解除される) |

| 関数 | 読み出す値 |
|---|---|
| `get_current_pos(ctrl)` | `ENC.pos` [deg] |
| `get_current_vel(ctrl)` | `ENC.vel` [rps] |
| `get_current_pot(ctrl)` | `pot_angle` [deg] |

### 使い方の注意

- **送る順番**:停止モードの間は `goal_pos`・`goal_vel` が毎周期0に戻ります。目標値は、モードを切り替えた後に送ってください。ゲインとプロファイルは、いつ送っても保持されます。
- **原点**:エンコーダー位置制御の0度は、「最後に停止モードを抜けた位置」です。
- **PWMモードに入るとき**:`goal_pwm` は停止モードでも残っているので、前回の値がすぐに出力されます。PWMモードに入る前に、`goal_pwm` を0にしておくと安全です。
- **プロファイル未設定**:位置制御モードで `max_vel` か `max_acc` が0のままだと、目標位置へステップ状に動きます(本書の「ah_pid_controller」の章を参照)。
- **ミューテックス**:セッター・ゲッターはミューテックスを取りますが、PIDタスクは取らずに共有変数を読み書きしています。ESP32では32bit以下の変数の読み書きは1命令で終わるので、値が壊れることは実用上ありません。ただし、複数の変数をまとめて一貫性のある状態で読むことは保証されていません。
- **周期**:`run_pid_pos` などは、PID周期とは別に `millis()` で $\Delta t$ を測っています。そのため、1ms単位の揺らぎがそのままPIDの計算に入ります。
