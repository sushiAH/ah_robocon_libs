# ah_feedback_libraries_for_esp32 仕様書

> プログラムは `firmware/apps/feedback_s3/src/main.cpp` です(旧 `src/send_odometry.cpp`)。

## 概要

ESP32-S3で、自己位置推定(オドメトリ)に使うセンサー値をまとめてPCへ送るファームウェアです。

- IMU(BNO055)から姿勢(クォータニオン)と角速度を読みます。
- 計測輪(フリーホイール)のエンコーダー2個(X方向・Y方向)から回転速度を読みます。
- これらを1つのバイナリパケットにして、**10ms周期(100Hz)** でUSBシリアルからPCへ送ります。

PC側では `ah_python_lib/recv_feedback.py` の `receive_packet` で受け取ります。

| ファイル | 内容 |
|---|---|
| `firmware/apps/feedback_s3/src/main.cpp` | パケット構造体、BNO055の読み出し、チェックサム、送信タスク、`setup()`/`loop()` |

### 依存

- `Adafruit_BNO055`(初期化だけに使う。データの読み出しはI2Cを直接操作)
- `Wire`(I2C)
- `ah_encoder_esp32`(`init_enc`, `update_enc`)
- `Adafruit_VL53L0X.h`(includeしているが使っていない)

## ハードウェア構成

| 項目 | 値 |
|---|---|
| マイコン | ESP32-S3 |
| I2C | SDA = GPIO18、SCL = GPIO17、1 MHz、タイムアウト10ms |
| I2Cマルチプレクサ | TCA9548A、アドレス `0x70`(`TCA_ADDR`)、チャンネル1にBNO055 |
| IMU | BNO055、アドレス `0x29`(ADRピンを3.3Vに接続)、センサーID 55 |
| エンコーダーX | PCNTユニット0、A相 GPIO9、B相 GPIO10、分解能2048 |
| エンコーダーY | PCNTユニット1、A相 GPIO6、B相 GPIO7、分解能2048 |
| シリアル | `Serial.begin(10000000)`(10 Mbps 指定) |

ESP32-S3のUSB CDC(ネイティブUSB)で通信する場合、ボーレートの指定は実際の速度に影響しません。

## パケット形式 `struct SensorData`

`__attribute__((packed))` で詰め物(パディング)をなくした、42バイトの構造体です。リトルエンディアンです。

| オフセット | サイズ | 型 | 名前 | 内容 | 単位 |
|---|---|---|---|---|---|
| 0 | 1 | uint8 | `packet_header` | 固定値 `0xAA` | – |
| 1 | 4 | uint32 | `timestamp_millis` | 送信時の `millis()` | ms |
| 5 | 4 | float | `q_w` | クォータニオン w | – |
| 9 | 4 | float | `q_x` | クォータニオン x | – |
| 13 | 4 | float | `q_y` | クォータニオン y | – |
| 17 | 4 | float | `q_z` | クォータニオン z | – |
| 21 | 4 | float | `ang_x_vel` | 角速度 x | rad/s |
| 25 | 4 | float | `ang_y_vel` | 角速度 y | rad/s |
| 29 | 4 | float | `ang_z_vel` | 角速度 z | rad/s |
| 33 | 4 | float | `enc_x_vel` | 計測輪Xの回転速度 | rps |
| 37 | 4 | float | `enc_y_vel` | 計測輪Yの回転速度 | rps |
| 41 | 1 | uint8 | `checksum` | 0〜40バイト目の排他的論理和 | – |

Pythonの `struct` フォーマットでは `"<BI9fB"` です(`struct.calcsize` = 42)。

### チェックサム

$$
\text{checksum} = \bigoplus_{i=0}^{40} b_i
$$

$\oplus$ はビットごとの排他的論理和(XOR)です。受信側で42バイトすべてのXORを取ると、正しいパケットなら0になります。

$$
\bigoplus_{i=0}^{41} b_i = 0
$$

## センサー値の換算

### クォータニオン(BNO055 レジスタ 0x20〜0x27)

各成分は符号付き16bit(リトルエンディアン)で、$2^{14} = 16384$ LSB が1.0です。

$$
q = \frac{\mathrm{int16}(\text{MSB} \cdot 2^8 + \text{LSB})}{16384}
$$

読み出し順は w, x, y, z です。

### 角速度(BNO055 レジスタ 0x14〜0x19)

各成分は符号付き16bitで、BNO055の既定の単位設定では 16 LSB = 1 deg/s です。ラジアン毎秒に換算します。

$$
\omega = \frac{\mathrm{int16}(\text{MSB} \cdot 2^8 + \text{LSB})}{16} \times \frac{\pi}{180} \quad [\text{rad/s}]
$$

z軸だけ、静止時のドリフトを抑えるための不感帯があります。

$$
|\omega_z| < 0.005 \ \text{rad/s} \;\Rightarrow\; \omega_z = 0
$$

### 計測輪の速度

`ah_encoder_esp32` の `update_enc` で計算した回転速度[rps]をそのまま入れます。

$$
v_{\text{enc}} = \frac{\Delta c}{\Delta t \cdot 2048} \quad [\text{rps}]
$$

並進速度[m/s]への換算は、PC側で計測輪の直径 $D$ を使って行います。

$$
v = v_{\text{enc}} \cdot \pi D
$$

## 関数

### `static bool bno055_read_len(uint8_t reg, uint8_t *buf, uint8_t len)`

アドレス0x29のBNO055から、レジスタ `reg` を先頭に `len` バイト連続で読みます。

1. `beginTransmission(0x29)` → `write(reg)` → `endTransmission(false)` で、レジスタ番号を送ります。ストップ条件は出さず、リピーテッドスタートで続けます。
2. `requestFrom(0x29, len)` で読み出し、届いたバイト数が `len` でなければ失敗です。
3. `buf` に格納して `true` を返します。

### `static bool read_bno055_burst(struct SensorData *pkt)`

1. 0x20から8バイト読み、クォータニオン4成分に換算してパケットに入れます。
2. 0x14から6バイト読み、角速度3成分に換算してパケットに入れます。
3. z軸角速度に不感帯をかけます。

途中で読み出しに失敗すると `false` を返します。その場合、失敗より前に更新した値だけが新しくなります。

### `static uint8_t calc_checksum(const struct SensorData *pkt)`

構造体の先頭から `sizeof(SensorData) - 1`(= 41)バイトのXORを計算します。パディングがないので、メモリ上の並びがそのまま送信バイト列になります。

### `static int select_i2c_channel(uint8_t channel)`

TCA9548Aに `1 << channel` を書き込み、指定したチャンネルだけを有効にします。`endTransmission` の戻り値(0なら成功)を返します。

### `static void send_feedback(void *pvParameters)`

送信を行うFreeRTOSタスクです。

**初期化**

1. `Wire.begin(18, 17)`、クロック1MHz、タイムアウト10msでI2Cを開始します。
2. エンコーダー2個を初期化します(1逓倍、分解能2048)。
3. I2Cミューテックスを取り、マルチプレクサをチャンネル1に切り替えます。
4. `Adafruit_BNO055(55, 0x29, &Wire)` を作り、`begin(OPERATION_MODE_IMUPLUS)` で開始します。IMUPLUSは、加速度とジャイロだけを融合するモードです(地磁気を使わないので、ヨー角は起動時の向きが基準になります)。
5. 初期化に失敗したら、「初期化失敗」をシリアルに出し続けて止まります。
6. 1秒待ってから、外部水晶を使う設定(`setExtCrystalUse(true)`)にします。
7. ミューテックスを返します。

**メインループ(10ms周期)**

1. `timestamp_millis = millis()` を入れます。
2. I2Cミューテックスを最大5ms待って取得できたら、チャンネル1に切り替えて `read_bno055_burst` を行います。取得できなかったときや失敗したときは、前回の値のまま送ります。
3. `update_enc` で2つのエンコーダーを更新し、速度をパケットに入れます。
4. チェックサムを計算し、`Serial.write` で42バイトを送ります。
5. `vTaskDelayUntil` で次の周期まで待ちます。

### `void setup()`

1. `Serial.begin(10000000)` を行います。
2. I2Cミューテックスを作ります。
3. `send_feedback` タスクを、スタック4096、優先度5で起動します。

### `void loop()`

`vTaskDelete(NULL)` で、Arduinoのloopタスクを削除します。

## 注意点

- BNO055のI2Cの仕様上の最大クロックは400kHzです。1MHzは仕様外なので、通信が不安定なときは下げてください。
- I2Cミューテックスは、ほかのタスクとI2Cを共有するために用意されています(VL53L0Xなどの距離センサーを追加する想定と思われます)。現在、I2Cを使うタスクは1つだけです。
- 初期化に失敗したときの無限ループには待ち時間が入っていません。シリアル出力が埋まり、タスクの監視(ウォッチドッグ)にかかる可能性があります。
- パケットのタイムスタンプは送信時刻です。センサーを読んだ時刻とは、最大で数ms違います。
