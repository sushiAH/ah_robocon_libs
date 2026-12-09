# ah_python_lib_ros_pkg 仕様書

> パッケージは `ros2/ah_python_lib_ros_pkg/` にあります。

## 概要

PC側(Ubuntu、ROS 2)からマイコンやモーターを操作するためのPythonライブラリです。
ROS 2のパッケージ `ah_python_lib`(ament_python)としてビルドし、`from ah_python_lib.xxx import *` で使います。

| ファイル | 相手 | 内容 |
|---|---|---|
| `ah_python_lib/ah_python_can.py` | ESP32(`ah_esp32_can` / `ah_esp32_25625`) | CANでコントロールテーブルの読み書き |
| `ah_python_lib/ah_python_ether.py` | ESP32(UDP) | UDPでの送受信(ESP32側は `ah_ether_libraries_for_esp32`) |
| `ah_python_lib/dyna_lib.py` | Dynamixel(Xシリーズ) | Dynamixel SDKを使ったモーター操作クラス |
| `ah_python_lib/recv_feedback.py` | ESP32-S3(`ah_feedback_libraries_for_esp32`) | シリアルのフィードバックパケット受信 |
| `ah_python_lib/__init__.py` | – | 空 |

---

## ah_python_can.py

### 前提

- `python-can` の `can.Bus` を引数 `bus` に渡します(例:`socketcan` の `can0`、1Mbps)。
- `can_id` は「`esp32_id + motor_id`」です(例:0x050のボードのモーター1なら 0x051)。
- `import asyncio`, `time`, `numpy` は使っていません。

### フレーム形式

ESP32側と同じです(`docs/spec/ah_can_libraries_for_esp32.md` の「ah_esp32_can」の章を参照)。

| 送信関数 | DLC | データ |
|---|---|---|
| `send_packet_1byte` | 2 | `[addr, data]`(data は0〜255) |
| `send_packet_4byte` | 5 | `[addr, b0, b1, b2, b3]`(int(data×1000) のリトルエンディアン) |
| `send_read_*_instruction` | 1 | `[addr]` |

### 数値の変換

送信時:

$$
n = \mathrm{int}(x \times 1000) \quad (\text{0方向に切り捨て}), \qquad b_j = \left\lfloor \frac{n}{2^{8j}} \right\rfloor \bmod 256 \quad (j = 0..3)
$$

Pythonの整数は2の補数として扱えるので、負の値もそのまま分解できます(`(-1 >> 8) & 0xFF = 0xFF`)。

受信時:

$$
n_{\text{u}} = b_3 \cdot 2^{24} + b_2 \cdot 2^{16} + b_1 \cdot 2^{8} + b_0, \qquad
n = \begin{cases} n_{\text{u}} & (n_{\text{u}} < 2^{31}) \\ n_{\text{u}} - 2^{32} & (n_{\text{u}} \ge 2^{31}) \end{cases}
$$

実装では、`struct.pack("<I", n_u)` → `struct.unpack("<i", …)` で符号付きに直しています。

### 関数一覧

**基本の送受信**

| 関数 | 処理 |
|---|---|
| `send_packet_1byte(can_id, table_addr, data, bus)` | `[table_addr, data]` を標準IDで送る |
| `send_packet_4byte(can_id, table_addr, data, bus)` | `data` を1000倍して整数にし、4バイトに分けて `[table_addr, b0, b1, b2, b3]` を送る |
| `from_int32_to_bytes(data)` | 整数を `(b0, b1, b2, b3)`(下位が先)のタプルにする |
| `receive_frame(period, bus)` | 下記 |

**`receive_frame(period, bus)` の処理**

1. `bus.recv(timeout=period)` でフレームを1つ待ちます。来なければ `(None, None)` を返します。
2. $\text{motor\_id} = (\text{ID} \;\&\; \mathtt{0x00F}) - 4$ を計算し、0〜3でなければ `(None, None)` を返します(返信IDは下位4ビットが4〜7)。
3. `data[0..3]` を符号付きint32に組み立てます。
4. `(ID − 4, 値)` を返します。1つ目は「元の要求先ID」(例:0x055 → 0x051)です。

返信フレームにはアドレスが入っていないので、位置と速度のどちらの返信かは区別できません。

**モード設定**(アドレス0に1バイトで送る)

| 関数 | 送る値 |
|---|---|
| `set_stop_mode(can_id, bus)` | 0 |
| `set_enc_pos_mode(can_id, bus)` | 1 |
| `set_potentio_pos_mode(can_id, bus)` | 2 |
| `set_enc_vel_mode(can_id, bus)` | 3 |
| `set_pwm_mode(can_id, bus)` | 4 |
| `set_current_mode(can_id, bus)` | 4(DJIモーター用。`set_pwm_mode` を呼ぶだけ) |
| `set_air_mode(can_id, bus)` | 5 |

**目標値・設定の書き込み**

| 関数 | アドレス | 形式 | 値の単位 |
|---|---|---|---|
| `set_goal_pos(can_id, data, bus)` | 1 | 4バイト(×1000) | deg |
| `set_goal_vel(can_id, data, bus)` | 2 | 4バイト(×1000) | rps |
| `set_goal_pwm(can_id, data, bus)` | 3 | 4バイト(×1000) | PWM(ESP32側で整数に切り捨て) |
| `set_goal_current(can_id, data, bus)` | 3 | 4バイト(×1000) | DJIモーターの電流指令値。`set_goal_pwm` を呼ぶだけ |
| `set_air(can_id, data, bus)` | 12 | 1バイト | 0 / 1 |
| `set_motor_rot_dir(can_id, data, bus)` | 13 | 1バイト | 0 / 1 |
| `set_profile_vel(can_id, data, bus)` | 14 | 4バイト(×1000) | deg/s |
| `set_profile_accel(can_id, data, bus)` | 15 | 4バイト(×1000) | deg/s² |
| `set_pos_pid_gain(can_id, p, i, d, bus)` | 6, 7, 8 | 4バイト×3フレーム | – |
| `set_vel_pid_gain(can_id, p, i, d, bus)` | 9, 10, 11 | 4バイト×3フレーム | – |
| `set_ff_gain(can_id, vel_gain, acc_gain, bus)` | 16, 17 | 4バイト×2フレーム | PWM/rps、PWM/(rps/s)(DCモーター版の前送り) |
| `set_pot_limit(can_id, min_angle, max_angle, bus)` | 18, 19 | 4バイト×2フレーム | deg(DCモーター版のポテンショの範囲制限) |
| `set_enc_limit(can_id, min_angle, max_angle, bus)` | 21, 22 | 4バイト×2フレーム | deg(エンコーダー・DJIの範囲制限。停止した位置が0、停止すると解除されるので、停止のあとに送る) |

**現在値の読み出し**

| 関数 | 処理 |
|---|---|
| `send_read_pos_instruction(can_id, bus)` | `[4]` を送る |
| `send_read_vel_instruction(can_id, bus)` | `[5]` を送る |
| `read_pos(can_id, bus)` | 要求を送り、`receive_frame(0.001)` で1ms待つ。返信元が `can_id` と一致すれば `(can_id, 値/1000)` [deg]、それ以外は `(None, None)` |
| `read_vel(can_id, bus)` | 同上。値は [rps] |
| `send_read_pot_instruction(can_id, bus)` | `[20]` を送る |
| `read_pot(can_id, bus)` | 同上。値はポテンショの角度 [deg](DCモーター版で、範囲制限が有効なときかポテンショ位置制御のとき) |

### 送り直し(`start_resend`、`can_resend.py`)

| 関数 | 内容 |
|---|---|
| `start_resend(bus, goal_period=0.05, config_period=1.0)` | 送り直しを始める。これ以降に送った指令の最新値を、モーターのCAN IDとアドレスごとに覚え、裏のスレッドで送り直す。戻り値は `CanResender`(`resent`:送り直した数、`errors`:送れなかった数) |
| `stop_resend()` | 送り直しを止め、覚えた値を捨てる |

動き:

1. `set_*` の関数は、送り直しが有効でも、その場でフレームを送ります。同時に、(モーターのCAN ID, アドレス)ごとに最新の中身と送った時刻を覚えます。
2. 裏のスレッドは10 msごとに、最後に送ってから周期(目標値1・2・3は `goal_period`、ほかは `config_period`)が経った値を送り直します。1回に送るのは8フレームまでで、目標値を先にします。
3. 停止モード(アドレス0に0)を送ったモーターは、目標値1・2・3を忘れます。
4. エンコーダーの範囲制限(21・22)は覚えません。読み出し要求(4・5・20)は、`set_*` ではないので覚えません。
5. 送り直しと新しい指令の送信は同じロックの中で行い、覚えている値が新しくなっていたら古い値は送りません。そのため、古い値が新しい値のあとに届くことはありません。
6. 送り直しで `can.CanError` が出たら、数えるだけで、次の周期にまた送ります。

すべての送信(読み出し要求を含む)は、モジュール共通のロックを取って行うので、複数のスレッドから同じバスに送っても安全です。

送り直しはプロセスに1つです。`start_resend` を2回呼ぶと、前のものを止めて作り直します。覚えた値は、`start_resend` に渡したバスへ送り直します。

### 注意点

- `read_pos`/`read_vel`/`read_pot` のID比較は、以前は `is not`(オブジェクトが同じかの比較)で、IDが257(0x101)以上だと常に `(None, None)` になっていました。`!=` に直しました(`tests/system` の「ID 0x100以上での読み出し」で確認)。
- 1msのタイムアウトに間に合わなかった返信は、受信キューに残ります。次の `read_*` で古い返信を読んでしまい、値がずれることがあります。
- 送信関数はどれも `bus.send` の例外を捕まえていません。送信バッファが一杯のときは `can.CanError` が出ます。

---

## ah_python_ether.py

UDPでESP32とやり取りするための関数です。ESP32側の受信ライブラリは `ah_ether_libraries_for_esp32` です(`docs/spec/ah_ether_libraries_for_esp32.md` 参照)。送る12バイトは、ESP32側の `RxPacket`(motor_id、table_addr、target の uint32 × 3)と同じ並びです。

| 関数 | 処理 |
|---|---|
| `init_udp()` | `0.0.0.0:12345` にバインドしたUDPソケットを返す(PCの受信用) |
| `udp_send(esp32_id, motor_id, table_addr, data, sock)` | `struct.pack("<III", motor_id, table_addr, data)`(12バイト)を `192.168.10.<esp32_id>:8888` に送る |
| `udp_receive(packet_format, sock)` | `recvfrom(1024)` で1パケット受け取り、`struct.unpack(packet_format, …)` した結果を返す |

`<III` は符号なし32bitなので、`data` に負の値や小数を渡すと `struct.error` になります。
`udp_receive` は受信するまで待ち続けます(タイムアウトなし)。

---

## dyna_lib.py

Dynamixel SDK(プロトコル2.0)を使ってDynamixelを操作するクラス `dxl_controller` です。

### モデル設定(モジュール定数)

`MY_DXL = "X_SERIES"` のとき、次の値を使います(XM430、XL430など)。

| 定数 | アドレス | サイズ | 内容 |
|---|---|---|---|
| `ADDR_ID` | 8 | 1 | ID(未使用) |
| `ADDR_CHANGE_MODE` | 11 | 1 | Operating Mode |
| `ADDR_TORQUE_ENABLE` | 64 | 1 | トルクON/OFF |
| `ADDR_POS_P_GAIN` | 84 | 2 | 位置PのPゲイン |
| `ADDR_GOAL_PWM` | 100 | 2 | 目標PWM |
| `ADDR_GOAL_VELOCITY` | 104 | 4 | 目標速度 |
| `ADDR_PROFILE_ACCELERATION` | 108 | 4 | プロファイル加速度 |
| `ADDR_PROFILE_VEL` | 112 | 4 | プロファイル速度 |
| `ADDR_GOAL_POSITION` | 116 | 4 | 目標位置 |
| `ADDR_PRESENT_VELOCITY` | 128 | 4 | 現在速度 |
| `ADDR_PRESENT_POSITION` | 132 | 4 | 現在位置 |
| `BAUDRATE` | – | – | 115200 |

ほかのシリーズ(PRO、P、XL320)の定数も書かれていますが、`MY_DXL` を変えると `LEN_GOAL_POSITION` などが未定義になり、クラスが動きません。

Xシリーズの主な単位(eManualの値):

| 項目 | 1単位 |
|---|---|
| 位置 | $360/4096 \approx 0.088$ deg(1回転 = 4096) |
| 速度・プロファイル速度 | 0.229 rpm |
| プロファイル加速度 | 214.577 rev/min² |
| PWM | 約0.113 %(最大 ±885) |

Operating Mode の値:0 = 電流、1 = 速度、3 = 位置、4 = 拡張位置(多回転)、5 = 電流制限付き位置、16 = PWM。

### モジュール関数

| 関数 | 処理 |
|---|---|
| `from_uint32_to_int32(value)` | $value > 2^{31}-1$ なら $value - 2^{32}$ を返す(符号付きに直す) |
| `goal_to_4byte(goal)` | `DXL_LOBYTE`/`DXL_HIBYTE`/`DXL_LOWORD`/`DXL_HIWORD` で、目標値を下位から4バイトのリストにする(SyncWrite用) |

### クラス `dxl_controller`

**クラス変数(全インスタンスで共有)**

| 変数 | 内容 |
|---|---|
| `portHandler` | シリアルポート。最初のインスタンス生成時に1回だけ開く |
| `packetHandler` | プロトコル2.0のパケット処理 |
| `groupSyncWrite_pos` | 目標位置(116、4バイト)のSyncWrite |
| `groupSyncWrite_vel` | 目標速度(104、4バイト)のSyncWrite |
| `groupSyncWrite_torque` | トルクON/OFF(64、1バイト)のSyncWrite |
| `_lock` | `threading.Lock`。ポートへの読み書きを排他する |

ポートはクラスで1つだけです。2つ目以降のインスタンスで別の `port_name` を渡しても、無視されて最初のポートが使われます。

**インスタンス変数**

| 変数 | 内容 |
|---|---|
| `dxl_id` | DynamixelのID |
| `mode` | Operating Mode |
| `initialize_pos` | 拡張位置モードで、初期化時の現在位置(原点オフセット) |

**メソッド**

| メソッド | 処理 |
|---|---|
| `__init__(port_name, dxl_id, mode)` | 初回だけポート・パケットハンドラ・SyncWriteを作り、ポートを開いてボーレートを設定する。その後、トルクOFF → `set_mode` → トルクON |
| `set_torque(torque)` | アドレス64に1バイト書く。`(通信結果, エラー)` を返す |
| `set_mode()` | `mode == 4` なら先に `read_pos()` で現在位置を `initialize_pos` に保存する。アドレス11に `mode` を書く |
| `write_pos(goal_pos)` | `mode == 4` なら `goal_pos + initialize_pos` にしてから、アドレス116に4バイト書く |
| `write_vel(goal_vel)` | アドレス104に4バイト書く |
| `write_profile_vel(v)` | アドレス112に4バイト書く |
| `write_profile_accel(a)` | アドレス108に4バイト書く |
| `write_pos_p_gain(p)` | アドレス84に2バイト書く |
| `write_goal_pwm(pwm)` | アドレス100に2バイト書く |
| `add_sync_param_pos(goal_pos)` | `mode == 4` ならオフセットを足し、4バイトにしてSyncWrite(位置)に追加する |
| `write_group_dyna_pos()` | ロックを取ってSyncWrite(位置)を送信し、パラメータを消す |
| `add_sync_param_vel(goal_vel)` | 4バイトにしてSyncWrite(速度)に追加する |
| `write_group_dyna_vel()` | ロックを取ってSyncWrite(速度)を送信し、パラメータを消す |
| `add_sync_param_torque(torque)` | トルクON/OFF(0/1)をSyncWrite(トルク)に追加する |
| `write_group_dyna_torque()` | ロックを取ってSyncWrite(トルク)を送信し、パラメータを消す |
| `read_pos()` | アドレス132を4バイト読み、符号付きにして返す |
| `read_vel()` | アドレス128を4バイト読み、符号付きにして返す |
| `close_port()` | ポートを閉じる |

拡張位置モード(4)では、PCから見た位置が「初期化した時点の位置を0とした相対位置」になります。

$$
\text{送る目標} = \text{goal} + \text{initialize\_pos}
$$

ただし `read_pos()` はオフセットを引かずに、Dynamixelの値をそのまま返します。

### 注意点

- `BAUDRATE` は115200に固定です。`ah_ros2_dynamixel-/README.md` には「1000000に設定してある」とあるので、Dynamixel側の設定と一致しているか確認が必要です。
- 書き込み・読み出しの通信結果とエラーは、呼び出し側で確認していません。
- `add_sync_param_*` はロックを取らずにパラメータを追加します。複数スレッドから同時に呼ぶと、送信中にパラメータが変わる可能性があります。

---

## recv_feedback.py

ESP32-S3から届くフィードバックパケット(`docs/spec/ah_feedback_libraries_for_esp32.md` 参照)を受け取ります。

| 関数 | 処理 |
|---|---|
| `calc_checksum(packet_data)` | バイト列全体のXORを返す |
| `receive_packet(struct_format, ser)` | 下記 |

**`receive_packet(struct_format, ser)` の処理**

1. `struct.calcsize(struct_format)` でパケット長 $L$ を求めます。
2. `ser.read(1)` で1バイト読みます。読めなければ `None` を返します。
3. ヘッダが `0xAA` でなければ、メッセージを表示して `None` を返します。このとき1バイトだけ読み捨てたことになるので、呼び続ければ次のヘッダに同期し直します。
4. 残り $L-1$ バイトを読みます。足りなければ `None` を返します。
5. 全体のXORが0でなければ、メッセージを表示して `None` を返します。
6. `struct.unpack(struct_format, …)` したタプルを返します。

`send_odometry.cpp` のパケットには `struct_format = "<BI9fB"` を使います。戻り値は次の順です。

```
(header, timestamp_ms, q_w, q_x, q_y, q_z, wx, wy, wz, enc_x_rps, enc_y_rps, checksum)
```

`ser` は `pyserial` の `Serial` で、`timeout` を設定しておくと、データが来ないときに `None` で戻ります。
`time`、`numpy` は使っていません。

---

## パッケージ情報

送り方(定期送信・周期・通信設定)の全体方針は、リポジトリ直下の `README.md` の「4. PC側の送り方の方針」にまとめています。

| 項目 | 値 |
|---|---|
| パッケージ名 | `ah_python_lib` |
| ビルド形式 | ament_python |
| 実行時の依存(package.xmlに未記載) | `python-can`、`dynamixel_sdk`、`pyserial` |

`test/` フォルダは、ROS 2のパッケージ作成時に自動で作られるテスト(著作権表記、flake8、pep257のチェック)です。今回のコメント整理の対象外です。
