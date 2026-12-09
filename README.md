# ah_robocon_libs

ロボコン用に作ったプログラム一式です。PC(Ubuntu + ROS 2)から、ESP32を通してDCモーター・DJIモーター・エアを動かし、Dynamixelを直接動かします。

このファイルでは、全体の構成と、すべてのプロジェクトに共通する約束ごとをまとめます。各ライブラリの使い方と使用例は `docs/usage.md` に、各部分の細かい仕様は `docs/spec/` の仕様書にあります(6章)。

---

## 1. ロボットの制御構成

### 1.1 全体像

```mermaid
graph LR
    subgraph ROS["ROS 2(PC)"]
        PS4["PS4コントローラー"] --> JOY["スティック入力"]
        JOY --> DRIVE["足回りノード<br>(速度指令に変換)"]
        AC["Action Client"] -- "動作の指示" --> AS1["Action Server<br>(機構A)"]
        AC -- "動作の指示" --> AS2["Action Server<br>(機構B)"]
        AS1 -- "Topic<br>/dyna_target_*" --> DYN["Dynamixelノード"]
        AS2 -- "Topic<br>/dyna_target_*" --> DYN
        FB["フィードバック受信"]
    end

    DRIVE --> PY["Python関数<br>(CAN送信)"]
    AS1 --> PY
    AS2 --> PY
    PY -- "USB" --> U2C["USB2CAN"]
    U2C -- "CAN<br>(指示値)" --> ESP["ESP32<br>(PID制御)"]
    ESP -- "PWM" --> MD["モーター<br>ドライバー"]
    MD --> M["モーター"]

    DYN -- "USB" --> U2D2["U2D2"]
    U2D2 -- "RS-485 / TTL" --> DXL["Dynamixel"]

    IMU["ESP32-S3<br>IMU・計測輪"] -- "USBシリアル" --> FB
```

制御は **3つの層** に分かれています。

| 層 | 担当 | やること |
|---|---|---|
| ROS 2 | 何をするか決める | 足回りはコントローラー入力、機構はActionで指示 |
| Python関数 | 指示値を届ける | CANで送る(`ah_python_can.py`)、Dynamixelに送る(`dyna_lib.py`) |
| ESP32 / Dynamixel | 指示どおりに動かす | 指示値に向けてモーターをPID制御する |

自己位置推定に使うIMUと計測輪の値は、別のESP32-S3からUSBシリアルで届きます(`firmware/apps/feedback_s3`、`recv_feedback.py`)。

### 1.2 ESP32:PID制御

```mermaid
graph LR
    CMD["指示値<br>(CANで受信)"] --> PID["PID制御"]
    PID -- "PWM" --> MD["モーター<br>ドライバー"]
    MD --> M["モーター"]
    M --> ENC["エンコーダ<br>ポテンショ"]
    ENC -- "現在値" --> PID
```

- CANで **指示値** を受け取ると、ESP32が現在値との差を見ながらPWMを調整します(10 ms周期)。
- PC側は指示値を送るだけでよく、細かい制御はESP32に任せられます。

### 1.3 Python関数:指示値の送信

- 指示値は **Pythonの関数を呼ぶだけ** で送れます(例:`set_goal_vel(can_id, 1.5, bus)`)。
- CANのIDやデータの詰め方は関数の中に隠れているので、ROS 2のノードからはモーターと値を指定するだけで済みます。

### 1.4 足回り:PS4コントローラーで操作

```mermaid
graph LR
    STICK["スティック入力<br>(前後・左右・旋回)"] --> CONV["各輪の速度指令に変換"]
    CONV --> PY["Python関数"]
    PY --> ESP["ESP32<br>(速度PID)"]
```

- スティックの傾きを、**足回りの各モーターの速度指令値** に変換して送ります。
- 操縦者が常に操作し続けるので、Actionは使わず、入力をそのまま指令値にしています。

### 1.5 機構:ROS 2のActionで指示

Actionは、ROS 2の通信方法の1つで、**時間のかかる動作** を頼むのに向いています。

| 通信 | 向いている用途 |
|---|---|
| Topic | センサー値など、流し続けるデータ |
| Service | すぐ終わる1回のやり取り |
| **Action** | **時間がかかる動作**。途中経過の確認や中断ができる |

1つの **Action Client** から、各機構の **Action Server** に動作を指示します。

```mermaid
sequenceDiagram
    participant AC as Action Client
    participant AS as Action Server(機構)
    participant ESP as ESP32 / Dynamixel

    AC->>AS: Goal:動作を指示
    AS->>ESP: 指示値を送信
    AS-->>AC: Feedback:途中経過
    AS->>ESP: 次の指示値を送信
    AS-->>AC: Result:完了
```

- **Goal**:「この動作をして」という指示
- **Feedback**:動作中の途中経過
- **Result**:動作が終わったことの報告
- 途中で **キャンセル** もできる

機構ごとにServerを分けているので、機構の追加や修正がしやすく、Client側は「どの機構に何をさせるか」だけを考えればよくなります。

### 1.6 機器のつながり

```
PC(Ubuntu + ROS 2)
 │
 ├─ can0(USB2CAN、SocketCAN、1 Mbps)
 │    ├─ ESP32 ─ ah_can(ah_esp32_can) + ah_pid ─ DCモーター×4、エンコーダー、ポテンショ、エア
 │    └─ ESP32 ─ ah_can(ah_esp32_25625, MCP2515)
 │                 └─ 内蔵TWAI(ah_dji_motor)─ DJI ESC(C620/C610)─ M3508・M2006 ×4
 │
 ├─ U2D2(USB-シリアル変換)
 │    └─ Dynamixel × N ─ ah_ros2_dynamixel + dyna_lib
 │
 ├─ USBシリアル
 │    └─ ESP32-S3 ─ ah_feedback ─ BNO055(IMU)、計測輪エンコーダー×2
 │
 └─ 有線LAN(UDP, 192.168.10.x)
      └─ ESP32 + W5500 ─ ah_ether(作りかけ)
```

| 経路 | PC側 | マイコン・機器側 | 主なデータ |
|---|---|---|---|
| CAN | `ros2/ah_python_lib_ros_pkg/ah_python_lib/ah_python_can.py`、`tools/can_gui` | `firmware/apps/dc_motor_ctrl`、`robomaster_ctrl` | モード、目標値、ゲイン、現在値 |
| Dynamixel | `ros2/ah_ros2_dynamixel`、`dyna_lib.py`、`ros2/ah_dyna_interfaces` | Dynamixel Xシリーズ | 目標位置・速度 |
| シリアル | `recv_feedback.py` | `firmware/apps/feedback_s3` | クォータニオン、角速度、計測輪の速度(100 Hz) |
| UDP | `ah_python_ether.py` | `firmware/lib/esp32_w5500` | モード・目標値など(ESP32側は作りかけ) |

### 1.7 設計の背景:ESP32 1台で4モーターを制御する理由

#### 方針

この構成は、**モータードライバー基板を自作しない** ための工夫です。

- マイコンは既製品のESP32(開発ボード)を使う
- モータードライバーも既製品を使う(PWM + 方向ピンで動かすタイプ)
- ESP32の内蔵機能を使い切り、**1台で4モーター** を担当させる

自作基板(マイコンとドライバーを1枚にまとめた基板)を作る手間と時間をかけずに、多数のモーターを動かせます。

#### ESP32の内蔵機能の使い方

| 内蔵機能 | ESP32の数 | 使っている数 | 使い方 | 効果 |
|---|---|---|---|---|
| パルスカウンタ(PCNT) | 8ユニット | 4 | 4モーターのエンコーダーを、ハードウェアで数える | CPUがパルスを数えなくてよい。割り込みも使わない |
| LEDC(PWM生成) | 16チャンネル | 4 | 20 kHz・10 bitのPWMを出す | ソフトでPWMを作らなくてよい |
| ADC1 | 8チャンネル | 4 | ポテンショの角度を読む | – |
| TWAI(CAN) | 1 | 1 | 1本のCANで4モーター分の指令を受ける | 4モーターでバス上の1ノード。IDも `esp32_id` 〜 `+7` の範囲で済む |
| CPU(2コア)+ FreeRTOS | 2コア | 2 | モーターごとにPIDタスクを立て、10 ms周期で回す | 4モーターを並行して、一定周期で制御できる |

「4モーター」という数は、CANのIDの決め方(下位4ビットのうち0〜3が受信、4〜7が返信)にも合わせてあります。
ピン配置(`ah_pid_esp`)は、初代ESP32(WROOM-32)を前提にしています。ESP32-S3などはGPIOの番号とADCのピンが違うので、使うときはピン配置を変える必要があります。

#### この構成の代償

ESP32の性能を使い切る構成なので、次のことが起きやすくなります。

| 代償 | 起きること | 関係する問題 |
|---|---|---|
| ピンが足りなくなる | 起動時の状態を決めるピン(GPIO12、2、15)まで、PWMやエンコーダーに使っている | 5章の「ストラッピングピンの使用」は、ミスというより **ピン数の制約からくる妥協**。起動時にこれらのピンを引っ張る回路をつながないようにする |
| 1台が止まると4モーターが止まる | ESP32が1回リセットされると、4モーター分のモード・ゲインがまとめて消える | 「1回送るだけだと動かない」問題の影響が4倍になる |
| 既製品どうしの配線が増える | ESP32とドライバー基板の間の配線やコネクタで、ノイズや接触不良が起きやすい | 「配線の問題だったかもしれない」症状 |
| モーターの電源とマイコンが近い | モーター電流の変動で、ESP32の電源電圧が下がりやすい | ブラウンアウト(電圧低下)によるリセット |

#### 代償への対処

基板を自作しない以上、これらはある程度は避けられません。ソフトとハードの両方で補います。

**ソフト(PC側)**

| 対処 | 内容 | 参照 |
|---|---|---|
| 指令の定期送信 | 目標値を20〜50 Hz、モード・ゲインを1 Hzで送り直す。ESP32がリセットされても、最大1秒で元の設定に戻る | 4.4 |
| CANの自動復帰 | `restart-ms 100` でバスオフから自動で戻す | 4.4 |
| コントローラー切断時の停止 | 足回りノードで入力が途切れたら速度0を送る | 4.4 |

**ハード(配線・電源)**

| 対処 | 内容 |
|---|---|
| 電源を分ける | ESP32(ロジック)とモーター(動力)の電源系統を分け、GNDだけを1点でつなぐ |
| コンデンサを足す | ESP32の電源の近くと、モータードライバーの電源入力に、電解コンデンサとセラミックコンデンサを入れる |
| コネクタ | ロック付きのコネクタを使い、振動で抜けたり接触不良になったりしないようにする |
| CANの配線 | ツイストペア線を使い、バスの両端に120 Ωの終端抵抗を入れる |
| リセットの確認 | 不調のときはESP32をUSBでつなぎ、シリアルモニタで起動メッセージ(`Brownout detector was triggered` や `rst:` の理由)を見る |

#### モーターを増やすとき

ESP32のボードを1枚足すごとに、4モーター増やせます。CANバスに並べてつなぎ、`esp32_id` を0x10ずつずらします(0x010、0x020、0x030、…)。
1 MbpsのCANには十分な余裕があります(4.8)。目標値だけを送る使い方なら、ボードを数枚増やしても問題ありません。

---

## 2. フォルダ構成

```
ah_robocon_libs/
├── README.md                     このファイル(全体の構成と共通の方針)
├── docs/
│   ├── usage.md                  使い方ガイド(各ライブラリの使い方と使用例)
│   └── spec/                     各部分の仕様書(処理内容、数式、通信形式、注意点)
│
├── firmware/                     [ESP32] VS Code + PlatformIO
│   ├── lib/                        自作ライブラリ(全アプリで共有)
│   │   ├── ah_control_table/         コントロールテーブルのアドレス定義
│   │   ├── utils/                    int32 → 4バイト変換
│   │   ├── ah_esp32_can/             CAN受信:DCモーター版(内蔵TWAI)
│   │   ├── ah_esp32_25625/           CAN受信:DJIモーター版(MCP2515。PCからはDC版と同じ形式)
│   │   ├── ah_dji_motor/             DJIモーター(M3508・M2006)の制御(内蔵TWAI、1 kHz)
│   │   ├── operating_mode/           動作モードの番号
│   │   ├── esp32_pcnt/               パルスカウンタの設定
│   │   ├── ah_encoder_esp32/         エンコーダー → 速度[rps]・角度[deg]
│   │   ├── ah_potentio_esp32/        ポテンショ → 角度[deg]
│   │   ├── ah_motor_driver/          モータードライバの出力(Cytron:PWM + 方向、IBT-2:RPWM + LPWM。混在可)
│   │   ├── ah_pid_controller/        位置型・速度型PID、台形プロファイル
│   │   ├── ah_pid_esp/               モーター1個分の制御タスクと共有変数
│   │   └── esp32_w5500/              W5500による有線LAN(UDP)通信(作りかけ)
│   └── apps/                       書き込むプログラム(1フォルダ = 1つのPlatformIOプロジェクト)
│       ├── dc_motor_ctrl/            DCモーター4個(ESP32)
│       ├── robomaster_ctrl/          DJIモーター4個(ESP32)
│       └── feedback_s3/              IMU・計測輪の値をPCへ送る(ESP32-S3)
│
├── ros2/                         [PC] ROS 2 Humble のパッケージ(colconでビルド)
│   ├── ah_python_lib_ros_pkg/      Pythonライブラリ(CAN、UDP、Dynamixel、フィードバック受信)
│   ├── ah_dyna_interfaces/         自作メッセージ(パッケージ名 dyna_interfaces)
│   └── ah_ros2_dynamixel/          DynamixelのROS 2ノード
│
├── tools/
│   ├── can_gui/                  [PC] CANモーターの調整用GUI
│   └── pid_tuner/                [PC] PIDゲインと前送りを自動で求めて設定するツール
│
├── tests/
│   ├── dc_pid/                   DCモーター版のPID・前送りのテスト(PCで実行)
│   ├── dji_sim/                  DJIモーター制御のシミュレーションテスト(PCで実行)
│   ├── can_resend/               CANの送り直し(start_resend)のテスト
│   ├── pid_tuner/                ゲイン同定ツールのテスト(模擬ボード+仮想CAN)
│   └── system/                   システムテスト(PC側のプログラム全体を模擬ボード相手に通しで動かす)
├── scripts/                      [PC] CANの立ち上げ、U2D2のudevルール
├── docker/                       [PC] ROS 2 HumbleのDocker環境(Raspberry Pi用)
└── .github/workflows/            自動ビルド(GitHub Actions)
```

足回りノード・Action Client・各機構のAction Serverなど、ロボットごとのROS 2ノードは、このリポジトリには含まれていません。

### ESP32側の仕組み

`firmware/apps/` の各アプリは、`platformio.ini` の `lib_extra_dirs = ../../lib` で `firmware/lib/` を参照します。PlatformIOは、`#include` されているライブラリだけを自動で探してビルドします。

- `dc_motor_ctrl` は `ah_esp32_can.h` をincludeするので、`ah_esp32_can` とPID関係のライブラリだけがビルドされます。
- `robomaster_ctrl` は `ah_esp32_25625.h` をincludeするので、`ah_esp32_25625` がビルドされます。

`ah_esp32_can` と `ah_esp32_25625` はどちらも `init_can` という関数を持っていますが、1つのアプリでは片方しかincludeしないので、ぶつかりません。

### 依存関係

```
[ESP32]
apps/dc_motor_ctrl ──→ ah_esp32_can ──→ ah_control_table, utils, ESP32-TWAI-CAN
                                    └──→ ah_pid_esp ──→ encoder(→ esp32_pcnt), potentio, pid_controller, motor_driver, operating_mode
apps/robomaster_ctrl ─→ ah_esp32_25625 ─→ ah_control_table, utils, mcp2515
                                      └──→ ah_dji_motor ─→ ah_pid_controller(台形プロファイル), operating_mode
apps/feedback_s3 ────→ ah_encoder_esp32, Adafruit BNO055
lib/esp32_w5500 ─────→ ah_control_table, ah_pid_esp, Ethernet_Generic

[PC]
ロボットのノード(足回り・Action Server) ─→ ah_python_lib(ah_python_can)
tools/can_gui ──────────────────────────→ ah_python_lib(ah_python_can)
tools/pid_tuner ────────────────────────→ ah_python_lib(ah_python_can)
ah_ros2_dynamixel ──────────────────────→ ah_python_lib(dyna_lib), dyna_interfaces, dynamixel_sdk
```

### 環境を決めているファイル

| ファイル | 決めていること |
|---|---|
| `firmware/apps/*/platformio.ini` | ボード、プラットフォーム(`espressif32 @ 6.9.0` = Arduino core 2.0.17)、外部ライブラリ |
| `ros2/*/package.xml` | ROS 2パッケージの依存関係(`rosdep` で入る) |
| `tools/can_gui/requirements.txt` | GUIのPythonパッケージ |
| `tools/pid_tuner/requirements.txt` | ゲイン同定ツールのPythonパッケージ |
| `tools/pid_tuner/README.md` | ゲイン同定ツールの使い方の手引き(内部の動きつき) |
| `tools/pid_tuner/feedforward.md` | 前送り(フィードフォワード)の仕様・パラメータ・使い方 |
| `tools/pid_tuner/pid_tuner_gui.py` | ゲイン同定ツールの画面版(CAN調整GUIとは同時に起動しない) |
| `docker/Dockerfile` | Raspberry Pi で使うROS 2 Humbleの環境 |
| `scripts/` | CANの通信速度・自動復帰、U2D2の設定 |

Arduino core は2.0.17に固定しています。今のコードは `ledcSetup` などの旧APIを使っていて、Arduino core 3.x ではビルドできないためです。

---

## 3. 共通の約束ごと

### CANの通信形式(DCモーター版・DJI版で共通)

| 項目 | 内容 |
|---|---|
| 通信速度 | 1 Mbps、標準ID(11 bit) |
| 受信ID(PC → ESP32) | `esp32_id + motor_id`(motor_id = 0〜3) |
| 返信ID(ESP32 → PC) | 受信ID + 4 |
| esp32_id | 0x10の倍数(0x010、0x020、…)。ボードごとに別の値にする |
| 書き込み | `[アドレス, 値(int32、1000倍、リトルエンディアン)]`(5バイト)または `[アドレス, 1バイト値]` |
| 読み出し | `[アドレス]`(1バイト)を送ると、4バイトで現在値が返る(返事にアドレスは入らない) |

アドレスの一覧は `docs/spec/ah_can_libraries_for_esp32.md` の「ah_control_table」の章にあります。PC側(`ah_python_can.py`)には、同じ番号を直接書いています。

### 単位

| 量 | 単位 |
|---|---|
| 角度(DCモーター) | deg |
| 速度(DCモーター) | rps(1秒あたりの回転数) |
| プロファイル最大速度・加速度 | deg/s、deg/s² |
| PWM | 10 bit(0〜1023) |
| Dynamixelの目標値 | Dynamixelの生の単位(位置は1回転 = 4096、速度は1 = 0.229 rpm) |

### 方針として決めたこと

| 項目 | 方針 |
|---|---|
| ファームウェア(ESP32側) | **今の動作を変えない**。動作上の問題は、できるだけPC側の送り方で対処する |
| 通信の信頼性 | **PC側で指令を定期的に送り直す**(次の章) |
| 状態の読み出し・生存確認 | ロボコン用途では基本的に行わない |
| CAN FD | 採用しない(次の章の最後) |

---

## 4. PC側の送り方の方針

### 4.1 背景:1回だけ送ると止まることがある

機構のAction ServerがGoalを受けたときに、CANやDynamixelに **1回だけ** 送る作りにしていたところ、「速度を指定してもモーターが動かない」ことがありました。

1回だけ送る方式では、次のどれかが1度でも起きると、次の指令が来るまで止まったままになります。

| 起きること | 結果 | 関係する機器 |
|---|---|---|
| 電圧低下・配線不良でマイコンがリセットされる | モード・ゲイン・プロファイルがすべて消え、停止モード・ゲイン0に戻る | ESP32 |
| 電源の瞬断でDynamixelが再起動する | トルクON(アドレス64)が0に戻る | Dynamixel |
| CANの通信エラーが続いてバスオフになる | PCが何も送れなくなる(SocketCANは設定しないと復帰しない) | PC |
| フレームやパケットが化ける・届かない | その指令だけが抜ける | 両方 |
| モードと目標を続けて送る | 停止モードの処理が目標を0で上書きすることがある(ESP32はデュアルコアのため) | ESP32 |

### 4.2 基本の考え方:「受け付ける」と「送る」を分ける

| 役割 | 担当 | やること |
|---|---|---|
| 受け付け | Action Server、トピックのコールバック | 目標値を **変数に保存する**(最初の1回はすぐ送ってよい) |
| 送信 | タイマー | 保存してある **最新の値を一定周期で** 送り続ける |

指令がどれだけ速く来ても、バスに流れる量は「周期 × 台数」で決まり、一定になります。届かなかった指令も、次の周期で届きます。

### 4.3 送る側の分担

| 経路 | 送るノード | ルール |
|---|---|---|
| CAN | 足回りノード、各機構のAction Server(**複数でよい**) | **1つのモーターには、1つのノードだけが送る** |
| Dynamixel | Dynamixelノード(**1つだけ**) | 他のノードはトピックで目標を渡す |

CANとDynamixelで扱いが違う理由は次のとおりです。

- **CAN**:SocketCANは、複数のプロセスからの送信をカーネルが順番に並べてバスに流します。状態を読まない方針なので返事の取り違えも起きず、複数のノードから送って問題ありません。ただし、2つのノードが同じモーターに別々の値を送ると、交互に上書きされて動きが乱れます。そのため、どのモーターをどのノードが担当するかを決めておきます。
- **Dynamixel**:シリアルポート(U2D2)は、1つのプロセスしか開けません。Dynamixelノードだけがポートを持ち、他のノードは `/dyna_target_*` トピックで目標を渡します。

---

### 4.4 CAN(ESP32)の送り方

#### 送るもの・周期

| 送るもの | 周期 | 備考 |
|---|---|---|
| 目標速度・目標PWM | 20〜50 Hz | 保存している最新値 |
| 目標位置 | 10〜20 Hz | 4.6の注意を参照 |
| モード、PIDゲイン、プロファイル、回転方向 | 1 Hz | ESP32がリセットされても、最大1秒で元に戻る |

ファームウェアのコードを確認すると、次の書き込みは **同じ値を何度送っても動きが変わりません**。そのため、定期的に送り直して問題ありません。

- 停止以外のモード、目標速度、目標PWM、目標位置、PIDゲイン、プロファイル、回転方向

停止モードも、止めておきたい間は送り続けて問題ありません(毎周期リセットされるだけです)。ただし、停止モードはエンコーダーの原点と目標値をリセットするので、動かしたいモーターに送らないよう、「保存しているモードを停止に切り替える」形で扱います(下の「機構のAction Server」の「止めるとき」)。

#### ライブラリの送り直しを使う(かんたんな方法)

上の周期での送り直しは、`ah_python_can` に任せられます。CANを使う各ノードで、バスを開いたあとに1行足すだけです。

```python
bus = can.Bus(interface="socketcan", channel="can0")
ahcan.start_resend(bus)    # これ以降の指令は、最新値を覚えて裏で送り直す
```

| 項目 | 動き |
|---|---|
| 新しい指令 | 呼んだその場で送る(遅れは増えない。仮想CANで0.3 ms未満) |
| 目標速度・目標PWM・目標位置 | 最後に送ってから50 ms経ったら送り直す |
| モード・ゲイン・プロファイル・回転方向・前送り・ポテンショの範囲制限・エア | 1秒ごとに送り直す |
| ノードが自分で送っている値 | 送ってから周期が経つまでは送り直さない(50 Hzで送っていれば、送り直しは0。バスの使用量は増えない) |
| 停止モード | 停止モードを送ったモーターは、目標値を忘れる(ファームウェアも停止で目標を0に戻すため)。停止モードだけを送り直す |
| エンコーダーの範囲制限(21・22) | 送り直さない(停止で原点が変わるので、古い範囲を送り直すと危ない) |
| 読み出し要求 | 送り直さない |
| 一度に出す量 | 10 msあたり8フレームまで(目標値が先)。設定を一度にたくさん送っても、バスを詰まらせない |

ボード3枚×4モーターで、ノードが何も送らないときの送り直しは約310フレーム/秒(1 Mbpsのバスの約3%)です。呼ばなければ今までどおり1回だけ送ります(GUIとゲイン調整ツールは使っていません)。

同じモーターを2つのノードから動かすと、それぞれが自分の覚えた値を送り直して指令がぶつかるので、1つのモーターは1つのノードだけが動かしてください。ノードが終わると送り直しも止まりますが、モーターは最後の指令のまま動き続けるので、終了時に停止を送るのは今までどおり必要です。

#### 足回りノード

スティック入力は流れ続けるので、入力ごとに速度指令を送っていれば、それが定期送信になります。次の2点だけ確認します。

| 確認すること | 理由 |
|---|---|
| `joy` ノードの `autorepeat_rate` を0より大きくする(例:20 Hz) | 0だとスティックを止めている間は入力が来ず、送信も止まる |
| 一定時間(例:0.5秒)入力が来なければ、速度0を送る | コントローラーの接続が切れたとき、最後の速度で走り続けないようにする(ファームウェアには通信断で止まる仕組みがないため) |

#### 機構のAction Server

ここが「1回だけ送る」になっていた部分です。`start_resend` を使うなら、Goalを受けたときに1回送り、キャンセル・完了のときに止める値を1回送るだけで十分です(送り直しはライブラリが行う)。使わない場合は、各Serverを次の形にします。

```
Action Server(機構A)
 ├ Goalを受ける      → 担当モーターの目標値・モードを変数に保存し、すぐ1回送る
 ├ タイマー(20〜50 Hz) → 保存した目標値を送る
 ├ タイマー(1 Hz)     → 保存したモード・ゲイン・プロファイルを送る
 └ キャンセル・完了   → 保存値を「止める値」(速度0、または停止モード)に変える
```

| 注意点 | 内容 |
|---|---|
| executor | Goalの処理中もタイマーが動くように、`MultiThreadedExecutor` と `ReentrantCallbackGroup` を使う |
| 止めるとき | 保存値を変えずに1回だけ停止を送っても、タイマーがすぐ元の指令を送り直す。必ず保存値を変える |
| モードと目標の順番 | モードを送ってから20 ms以上空けて目標を送ると、初回から確実(定期送信があれば次の周期で直るので必須ではない) |
| 共通化 | 「担当モーターの保存値を持ち、タイマーで送る」部分をクラスにしておけば、どのServerでも使い回せる |

#### 通信の設定

SocketCANを、バスオフから自動で復帰するように立ち上げます。

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
```

---

### 4.5 Dynamixelの送り方

#### 経路

```
機構のAction Server ──(Topic /dyna_target_pos など)──→ Dynamixelノード ──(SyncWrite)──→ U2D2 → Dynamixel
```

Action Serverは、目標が変わったときにトピックを1回送るだけで構いません。最新値を保持して送り続けるのは、Dynamixelノードの役目です。

#### 送るもの・周期

| 送るもの | 周期 | 方式 |
|---|---|---|
| 目標位置(アドレス116) | 10〜20 Hz | SyncWrite(全台を1パケット、返事なし) |
| 目標速度(アドレス104) | 10〜20 Hz | SyncWrite |
| トルクON(アドレス64 = 1) | 1 Hz | SyncWrite(電源の瞬断で0に戻るため) |
| 動作モード(アドレス11) | 送り直さない | トルクOFFでないと書き込めない(EEPROM領域)。電源を切っても残る |

1台ずつ書いて返事を待つ方式(`write4ByteTxRx`)は、台数が増えるとすぐに詰まります(4.8)。定期送信には、必ずSyncWriteを使います。

#### Dynamixelノードの形

```
Dynamixelノード
 ├ トピックを受ける   → IDごとの最新の目標値を保存する(上書き)
 ├ タイマー(10〜20 Hz) → 保存している全IDの目標をSyncWriteで送る
 └ タイマー(1 Hz)     → 全IDにトルクON(1)をSyncWriteで送る
```

`dyna_handler_sync_node.py` は、この形で実装済みです(新しい目標は10 ms以内に送り、届かない間も50 msごとに送り直す)。詳しくは `docs/spec/ah_ros2_dynamixel.md` を参照してください。初版とv2のノードは、1回しか送らない旧方式のままです。

#### 通信の設定

| 設定 | 推奨値 | 効果 |
|---|---|---|
| ボーレート | 1 Mbps(`dyna_lib.py` の `BAUDRATE` とDynamixel本体の両方) | 115200 bpsの約9倍速い。今はコード(115200)とREADME(1 Mbps)が食い違っている |
| U2D2の low_latency | 毎回設定する(`setserial /dev/ttyUSB0 low_latency`、udevルールで自動化できる) | 返事待ちが最大16 msから約1 msになる |
| 返信遅延時間(アドレス9) | 0(初期値は250 = 0.5 ms) | 返事を待つ読み書きが速くなる |

#### Dynamixelで送り直しても直らないもの

過負荷・過熱などでハードウェアエラーが起きると、Dynamixelは自動でトルクを切ります。このエラーは **再起動命令(Reboot)を送るまで消えず**、トルクONを送り直しても動きません。状態を読まない方針なので、この場合は自動では復帰しません。頻繁に起きるようなら、ハードウェアエラー(アドレス70)を1〜2 Hzで読み、エラーがあれば再起動命令を送る処理を追加します。

---

### 4.6 位置制御での注意

定期的に送り直す方式は、**速度制御・PWMではそのまま使えます**。位置制御では、次の点に注意が必要です。

| 場面 | 起きること |
|---|---|
| ESP32のエンコーダー位置制御で、ESP32がリセットされた | エンコーダーの原点が「リセットされた時点の位置」に変わる。そこへ古い目標位置を送り直すと、思わぬ位置へ動く |
| ESP32のポテンショ位置制御 | 角度は絶対値なので、送り直しても問題ない |
| Dynamixelの位置モード(3) | 1回転以内の絶対位置なので、送り直しても問題ない |
| Dynamixelの拡張位置モード(4) | 電源を入れ直すと多回転分の位置が1回転以内に戻る。`dyna_lib.py` の原点オフセットも起動時にしか計算しないので、古い目標を送り直すとずれた位置へ動く |

生存確認をしない方針なので、リセットを検出できません。ESP32のエンコーダー位置制御と、Dynamixelの拡張位置モードでは、「リセットされたら思わぬ動きをする可能性がある」ことを前提に使ってください。

### 4.7 送り方のまとめ

| 経路 | 送るノード | 目標値 | 設定 | 方式 |
|---|---|---|---|---|
| CAN 足回り | 足回りノード | スティック入力ごと(`autorepeat_rate` 20 Hz) | 1 Hz | 1フレームずつ |
| CAN 機構 | 各Action Server | 20〜50 Hz(位置は10〜20 Hz) | 1 Hz | 1フレームずつ |
| Dynamixel | Dynamixelノードだけ | 10〜20 Hz | トルクON 1 Hz | SyncWrite |

### 4.8 バスの負荷の見積もり

| 内容 | 1回の時間 | 例 | 占有率 |
|---|---|---|---|
| CAN 目標値(5バイト) | 約0.105 ms | 8台 × 50 Hz | 約4.2 % |
| CAN 設定の再送(1台あたり最大10フレーム:モード、ゲイン6、プロファイル2、回転方向) | 約1 ms | 8台 × 1 Hz | 約0.8 % |
| Dynamixel SyncWrite 12台(74バイト) | 1 Mbps:約0.74 ms / 115200 bps:約6.4 ms | 20 Hz | 約1.5 % / 約13 % |
| Dynamixel トルクON SyncWrite 12台(38バイト) | 1 Mbps:約0.38 ms | 1 Hz | 0.1 %未満 |
| Dynamixel 1台ずつ書いて返事を待つ(参考) | 1台 約2〜4 ms(low_latencyあり、1 Mbps) | 12台 × 20 Hz | 約50〜100 % |

CANは1 Mbpsのままで、DynamixelはSyncWriteと1 Mbpsにすれば、どちらも数%に収まります。

### 4.9 採用しなかったこと

**生存確認(現在値の定期的な読み出し)**

- 理由:ロボコン用途では、モーターの状態を読む必要があまりないため。自己位置は `firmware/apps/feedback_s3`(計測輪とIMU)から別系統で取っている。
- 影響:マイコンやDynamixelのリセットを検出できない。ESP32の設定は1 Hzの再送で、最大1秒以内に戻る。Dynamixelのハードウェアエラーは検出できず、自動では戻らない(4.5)。
- 必要になったら:アドレス4・5(ESP32)、64・70(Dynamixel)を1〜2 Hzで読めば、負荷は0.1 %程度で済む。

**CAN FD**

- 理由:今の規模(数台〜十数台、目標値の送信が中心)では、1 MbpsのCANで足りるため。
- 必要になること:ESP32(S3など)はCAN FDに対応していないので、CAN FDコントローラ(MCP2518FDなど)の追加か、マイコンの交換が必要。バス上の全ノードとPC側のUSB-CAN変換もFD対応にする必要があり、全ボードのファームウェアを書き換えることになる。DJIのESCは従来のCANなので、DJIモーター側のバスはFDにできない。
- 検討する時期:状態を高い頻度で読む必要が出て、基板を作り直すとき。

---

## 5. 既知の問題

ファームウェアはなるべく変えない方針なので、修正したもの(「済」)以外は残っています。詳しくは `docs/spec/` の各仕様書の「注意点」にあります。

| 重要度 | 場所 | 問題 | PC側での対処 |
|---|---|---|---|
| 高 | ah_pid_esp / ah_esp32_can | 通信が途切れても止まらない(最後の指令で動き続ける) | コントローラーの切断は足回りノードで検出して速度0を送る(4.4)。PC自体が落ちた場合は対処できない |
| 済 | ah_pid_esp | ポテンショ位置モードの開始直後、目標を送るまでの間、0°(範囲制限があれば下端)へ向かって動く | PCから目標が来るまでは、その時の角度を目標にするよう修正(`tests/system` で確認) |
| 済 | ah_pid_esp | ポテンショの回せる範囲を超えても止まらない(ポテンショが壊れる) | 範囲制限(アドレス18〜20)を追加。`set_pot_limit` を送ると、端でさらに進む向きの出力を0にする(どのモードでも) |
| 済 | ah_pid_esp / ah_dji_motor | ポテンショのない機構(エンコーダー・DJI)では、範囲の端で止める仕組みがない | エンコーダーの範囲制限(アドレス21・22、`set_enc_limit`)を追加。停止した位置が0で、停止すると解除される |
| 高 | ah_pid_esp | 停止モードで目標PWMが0に戻らない | PWMモードに入る前に目標PWM = 0を送る(GUIは対応済み) |
| 済 | ah_esp32_25625 | ゲインを0に戻せない、位置指令が度に換算されていない、返信が1000倍されていない、モードが停止しか使えない | `ah_dji_motor` に置き換えて解消(PCからDC版と同じ形式で操作できる) |
| 中 | ah_encoder_esp32 | 高速回転でエンコーダーのカウントを取りこぼす | なし |
| 済 | ah_pid_controller | 速度PIDの増分の切り捨てで、小さい偏差が残る | 出力を小数のまま保持するよう修正(`tests/dc_pid` で確認) |
| 中 | CAN全体 | 返事にアドレスが入らず、位置と速度の返事を区別できない | 要求ごとに古い返事を捨てる(GUIは対応済み) |
| 済 | ah_python_can | `read_pos`/`read_vel` のID比較が `is not` で、ID 0x101以上だと必ず失敗する | `!=` に修正(`tests/system` で確認) |
| 中 | dyna_lib | ボーレートがREADMEと食い違っている | 4.5の設定 |
| 済 | dyna_handler_sync_node | 目標を1回しか送らない、トルクONを送り直さない | 修正済み(最新値の送り直しとトルクONの定期送信) |
| 低 | 各所 | ストラッピングピン(GPIO12、2、15)の使用(ピン数の制約による妥協、1.7)、GPIO5の重複、旧API | 起動時にこれらのピンを引っ張る回路をつながない |

---

## 6. 仕様書の一覧

ライブラリを自分のコードから使うときは、先に `docs/usage.md`(使い方ガイド)を見てください。ここに挙げる仕様書は、ライブラリの中で何をしているかを詳しく説明したものです。

| 部分 | 仕様書 | 置き場所 |
|---|---|---|
| ESP32 CAN受信 | `docs/spec/ah_can_libraries_for_esp32.md` | `firmware/lib/ah_esp32_can` ほか、`firmware/apps/dc_motor_ctrl`、`robomaster_ctrl` |
| ESP32 PID制御 | `docs/spec/ah_pid_libraries_for_esp32.md` | `firmware/lib/ah_pid_esp` ほか |
| ESP32 DJIモーター制御 | `docs/spec/ah_dji_motor.md` | `firmware/lib/ah_dji_motor` |
| ESP32 有線LAN | `docs/spec/ah_ether_libraries_for_esp32.md` | `firmware/lib/esp32_w5500` |
| ESP32 フィードバック送信 | `docs/spec/ah_feedback_libraries_for_esp32.md` | `firmware/apps/feedback_s3` |
| PC Pythonライブラリ | `docs/spec/ah_python_lib_ros_pkg.md` | `ros2/ah_python_lib_ros_pkg` |
| ROS 2メッセージ | `docs/spec/ah_dyna_interfaces.md` | `ros2/ah_dyna_interfaces` |
| ROS 2 Dynamixelノード | `docs/spec/ah_ros2_dynamixel.md` | `ros2/ah_ros2_dynamixel` |
| CAN調整GUI | `docs/spec/can_gui_project.md` | `tools/can_gui` |
| PIDゲインの同定 | `docs/spec/pid_tuner.md` | `tools/pid_tuner` |
| 全体テストの報告 | `docs/test_report.md` | `tests/` 全体 |

---

## 7. セットアップ

### 7.1 リポジトリを取得する

```bash
git clone https://github.com/<組織名>/ah_robocon_libs.git
```

### 7.2 ESP32(VS Code + PlatformIO)

| アプリ | ボード | 用途 |
|---|---|---|
| `firmware/apps/dc_motor_ctrl` | ESP32(esp32dev) | DCモーター4個 |
| `firmware/apps/robomaster_ctrl` | ESP32(esp32dev) | DJIモーター4個 |
| `firmware/apps/feedback_s3` | ESP32-S3(esp32-s3-devkitc-1) | IMU・計測輪 |

1. VS Codeで、書き込みたいアプリのフォルダ(例:`firmware/apps/dc_motor_ctrl`)を開きます。`platformio.ini` があるフォルダを開くと、PlatformIOのプロジェクトとして認識されます。
2. PlatformIOの「Build」でビルドし、「Upload」で書き込みます。
3. ボードごとに `ESP32_ID`(CANのID)を変えるときは、`src/main.cpp` の定数を書き換えます。0x10の倍数にしてください。

コマンドで行う場合:

```bash
pio run -d firmware/apps/dc_motor_ctrl -t upload
```

**ライブラリのバージョンを固定する(最初に1回)**

`platformio.ini` の外部ライブラリは、まだバージョンを固定していません。実機で動くことを確認できたら、次の手順で固定します。

1. `pio pkg list -d firmware/apps/<アプリ>` で、実際に使われたバージョンを表示します。
2. `lib_deps` に、そのバージョンを書きます。

```ini
lib_deps =
    adafruit/Adafruit BNO055 @ 1.6.4
    https://github.com/handmade0octopus/ESP32-TWAI-CAN.git#<タグまたはコミット>
```

固定しておかないと、ライブラリが更新されたときに、同じコードでも動きが変わることがあります。

### 7.3 PC(Ubuntu 22.04、ROS 2 Humble)

```bash
mkdir -p ~/ros2_ws/src
ln -s ~/ah_robocon_libs/ros2 ~/ros2_ws/src/ah_robocon_libs
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
pip3 install python-can
colcon build
source install/setup.bash
```

ロボットごとのノード(足回り、Action Serverなど)も、同じ `~/ros2_ws/src` に置けば一緒にビルドされます。

WSL2では、標準の状態ではSocketCANやUSB機器(U2D2、USB2CAN)を使えません。ビルドと開発はWSL2で行い、実機をつないで動かすのはRaspberry Piで行う、という分担にします。

### 7.4 Raspberry Pi(Ubuntu 24.04 + Docker)

```bash
cd ~/ah_robocon_libs
./scripts/setup_can.sh          # can0を1 Mbps、restart-ms 100で立ち上げる
./scripts/install_udev.sh       # U2D2を /dev/dynamixel にし、low_latencyにする(最初に1回)
cd docker
docker compose up -d --build
docker compose exec ros2 bash
```

コンテナの中で:

```bash
cd /ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 run ah_ros2_dynamixel dyna_handler_sync_node --ros-args \
  --params-file src/ah_robocon_libs/ah_ros2_dynamixel/config/dyna_params.yaml \
  -p port_name:=/dev/dynamixel
```

| 設定 | 理由 |
|---|---|
| `network_mode: host` | SocketCAN(can0)はホストのネットワークに属するので、コンテナから使うために必要。ROS 2の通信(DDS)も、そのままホストと共有できる |
| `devices: /dev/dynamixel` | U2D2をコンテナに渡す |
| `volumes: ../ros2` | リポジトリのROS 2パッケージを、コンテナのワークスペースに見せる |

can0の立ち上げは、ホスト(Raspberry Pi)側で行います。ロボットごとのノードもコンテナで動かす場合は、`compose.yaml` の `volumes` にそのフォルダを追加します。

### 7.5 CAN調整GUI

```bash
pip3 install -r tools/can_gui/requirements.txt
PYTHONPATH=ros2/ah_python_lib_ros_pkg python3 tools/can_gui/can_gui.py
```

ROS 2のワークスペースを `source` している場合は、`PYTHONPATH` の指定はいりません。

ゲインと前送りは、ステップ応答から自動で求めて設定することもできます(`tools/pid_tuner`、`docs/usage.md` の3.1)。

```bash
pip3 install -r tools/pid_tuner/requirements.txt
cd tools/pid_tuner && PYTHONPATH=../../ros2/ah_python_lib_ros_pkg python3 pid_tuner.py
```

### 7.6 自動ビルド(GitHub Actions)

`push` と `pull_request` のたびに、`.github/workflows/build.yml` が次を確かめます。

| ジョブ | 確かめること |
|---|---|
| `firmware` | 3つのアプリが `pio run` でビルドできるか |
| `ros2` | `ros:humble-ros-base` のコンテナで、`rosdep` と `colcon build` が通るか |
| `dji_sim` | DJIモーター制御のシミュレーションテスト(`tests/dji_sim/run.sh`)がすべて合格するか |
| `dc_pid` | DCモーター版の速度PIDに定常偏差が残らないか、前送りが0なら以前と同じ出力か、範囲制限の計算、モータードライバ(Cytron・IBT-2)の出力(`tests/dc_pid/run.sh`) |
| `system` | システムテスト(`tests/system/run.sh`)の10の場面がすべて合格するか(CIではGUIの確認は省く) |
| `can_resend` | `ah_python_can` の送り直し(`start_resend`)が、すぐ送る・周期どおり送り直す・停止で目標を忘れる・範囲制限を送り直さない・一度に出す量を抑える、の8項目に合格するか(`tests/can_resend/run.sh`) |
| `pid_tuner` | ゲイン同定ツールを、模擬ボード(DC・M3508・M2006、ポテンショ付きDC)相手に通しで実行して合格し、範囲を決めた調整で機構が範囲を出ないか、ファームウェアの範囲制限(ポテンショ・エンコーダー)で止まるか(`tests/pid_tuner/run.sh`) |

実機での動作までは確かめません。「ビルドが壊れていない」ことの確認です。

### 7.7 シミュレーションテストを手元で実行する

```bash
./tests/dji_sim/run.sh
```

DJIモーターの制御(速度・位置・回転方向・オフライン・制御テーブルの処理など12項目)を、モーターの物理モデルと組み合わせてPC上で確かめます。`g++` があれば実行できます。`ah_dji_motor` や `ah_pid_controller` を変更したら、実機に書き込む前に実行してください。

```bash
./tests/pid_tuner/run.sh
```

ゲイン同定ツールを、ESP32のかわりの模擬ボード(ファームウェアのPID計算とモーターのモデル)に仮想CANでつないで、同定からゲインの確認までを通しで実行します。範囲を決めた調整(ポテンショ・エンコーダー・DJI、11の場面)も含みます。`g++` と `tools/pid_tuner/requirements.txt` のパッケージが必要です(5分ほどかかります)。

```bash
./tests/system/run.sh
```

システムテストです。ESP32のかわりの模擬ボード(4モーター。DC版はファームウェアのPID・前送り・範囲制限の計算、DJI版は `ah_dji_motor` をそのまま使う)を仮想CANにつなぎ、PC側のプログラムを通しで動かします。結果の読み方は `docs/test_report.md` にあります。

```bash
./tests/can_resend/run.sh
```

`ah_python_can` の送り直し(`start_resend`)を、仮想CANで確かめます(`python-can` と `numpy` があれば実行できます。30秒ほど)。

---

## 8. 旧リポジトリからの移行

### 8.1 旧リポジトリとの対応

| 旧リポジトリ | 新しい場所 |
|---|---|
| `ah_can_libraries_for_esp32` | `firmware/lib/` の `ah_control_table`、`utils`、`ah_esp32_can`、`ah_esp32_25625`。`examples/` は `firmware/apps/dc_motor_ctrl`、`robomaster_ctrl` の `src/main.cpp` |
| `ah_pid_libraries_for_esp32` | `firmware/lib/` の各フォルダ |
| `ah_ether_libraries_for_esp32` | `firmware/lib/esp32_w5500` |
| `ah_feedback_libraries_for_esp32` | `firmware/apps/feedback_s3/src/main.cpp`(旧 `src/send_odometry.cpp`) |
| `ah_python_lib_ros_pkg` | `ros2/ah_python_lib_ros_pkg` |
| `ah_dyna_interfaces` | `ros2/ah_dyna_interfaces` |
| `ah_ros2_dynamixel-` | `ros2/ah_ros2_dynamixel` |
| `can_gui_project` | `tools/can_gui` |
| 各リポジトリの `SPEC.md` | `docs/spec/<旧リポジトリ名>.md` |

### 8.2 移行のしかた

**方法A:新しいリポジトリとして始める(簡単)**

1. GitHubに新しいリポジトリ `ah_robocon_libs` を作ります。
2. このフォルダを最初のコミットとして登録します。
3. 旧リポジトリのREADMEに「`ah_robocon_libs` に移動しました」と書き、アーカイブにします(旧リポジトリに履歴が残ります)。

**方法B:履歴も1つのリポジトリにまとめる**

`git subtree` で、旧リポジトリを履歴ごと取り込んでから、新しい構成へ移動します。

```bash
git init ah_robocon_libs && cd ah_robocon_libs
git commit --allow-empty -m "init"
git subtree add --prefix=_import/ah_pid_libraries_for_esp32 https://github.com/sushiAH/ah_pid_libraries_for_esp32 main
git subtree add --prefix=_import/ah_can_libraries_for_esp32 https://github.com/sushiAH/ah_can_libraries_for_esp32 main
# …残りの6つも同じように取り込む
```

取り込んだ後、`git mv` で新しい構成の場所へ移動し、このフォルダの内容(コメント整理、仕様書、設定ファイル)で上書きしてコミットします。`git log --follow` で、移動前の履歴もたどれます。

### 8.3 あわせて決めておくこと

| 項目 | おすすめ |
|---|---|
| 置き場所 | 個人アカウントではなく、部・チームのGitHub Organization(管理する人が変わっても引き継げる) |
| ライセンス | 決めておく(例:MIT)。今は `package.xml` が `TODO` のまま |
| 大会ごとのタグ | 大会で使ったコミットにタグを付ける(例:`git tag 2026-kanto`)。後から同じものを再現できる |
| 解説記事(esa) | 正確な仕様はこのリポジトリの文書に置き、esaは講習・使い方の流れ・トラブル事例にして、ここへリンクする |
