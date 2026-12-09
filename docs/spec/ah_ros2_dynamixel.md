# ah_ros2_dynamixel 仕様書

> パッケージは `ros2/ah_ros2_dynamixel/` にあります(旧リポジトリ名 `ah_ros2_dynamixel-`)。

## 概要

ROS 2のトピックで受け取った目標値を、Dynamixelに書き込むノードです。
Dynamixelの操作には `ah_python_lib/dyna_lib.py` の `dxl_controller` を使います。

改良の段階ごとに3つのノードがあります。

| ファイル | 実行名 | 特徴 |
|---|---|---|
| `ah_ros2_dynamixel/dyna_handler_node.py` | `dyna_handler_node` | 初版。トピックが来た時点でモーターを立ち上げる。ID0・1の速度をpublishする |
| `ah_ros2_dynamixel/dyna_handler_node_v2.py` | `dyna_handler_node_v2` | yamlのパラメータで、起動時に全モーターを立ち上げる。1件ずつ書き込む |
| `ah_ros2_dynamixel/dyna_handler_sync_node.py` | `dyna_handler_sync_node` | **推奨**。v2と同じ立ち上げ方。最新の目標を保持し、SyncWriteで送り直し続ける。トルクONも定期的に送る |
| `ah_ros2_dynamixel/__init__.py` | – | 空 |

設定ファイルは `config/dyna_params.yaml` にあります(下記)。

### 依存

- `rclpy`
- `dyna_interfaces.msg` の `DynaTarget`、`DynaFeedback`(`ah_dyna_interfaces` プロジェクトの自作メッセージ。`docs/spec/ah_dyna_interfaces.md` 参照)
- `ah_python_lib.dyna_lib`

`package.xml` には `rclpy` と `std_msgs` だけが書かれていて、`dyna_interfaces` と `ah_python_lib` への依存は書かれていません。

### メッセージ

定義は `ah_dyna_interfaces/msg/` にあります。

| メッセージ | フィールド | 型 | 内容 |
|---|---|---|---|
| `DynaTarget` | `id` | uint8 | DynamixelのID |
| | `target` | int32 | 目標値(Dynamixelの生の単位。位置なら 1回転 = 4096、速度なら 1 = 0.229 rpm) |
| `DynaFeedback` | `id` | uint8 | ID(初版ノードでは設定せず0のまま) |
| | `data` | float32[2] | 初版で使用。`data[0]` が右、`data[1]` が左の角速度[rad/s] |

## トピック

| トピック | 型 | 内容 |
|---|---|---|
| `/dyna_target_pos` | `DynaTarget`(購読) | 目標位置 |
| `/dyna_target_extpos` | `DynaTarget`(購読) | 拡張位置モードの目標位置 |
| `/dyna_target_vel` | `DynaTarget`(購読) | 目標速度 |
| `/feedback` | `DynaFeedback`(配信) | 初版だけ:ID0・1の速度 |

---

## dyna_handler_node.py(初版)

ノード名:`dyna_handler`

### パラメータ

| 名前 | 既定値 | 内容 |
|---|---|---|
| `port_name` | `/dev/ttyUSB1` | シリアルポート |

モジュール定数 `SERIAL_PORT_NAME = "/dev/ttyUSB2"` もあります。`__init__` の中では同名のローカル変数にパラメータの値を入れて使い、コールバックではモジュール定数を使います。
ただし、ポートは最初に作ったインスタンス(ID0)が開いたものが共有されるので、実際にはパラメータのポートが使われます。

### `__init__`

1. 3つのトピックを購読します(キュー10)。
2. ID0とID1を速度モード(1)で立ち上げます(`self.dxl_1`、`self.dxl_2`)。
3. `/feedback` のパブリッシャーを作ります。
4. 立ち上げ済みのモーターを入れる辞書 `id_instance_dict` を用意します。
5. 10ms周期で `publish_feedback` を呼ぶタイマーを作ります。
6. 速度の換算係数を計算します。

   $$
   k = \frac{0.229 \times 2\pi}{60} \ \left[\frac{\text{rad/s}}{\text{unit}}\right]
   $$

### コールバック

| コールバック | 初めてのIDのとき | その後 |
|---|---|---|
| `dyna_target_pos_callback` | 位置モード(3)で立ち上げる。IDが3なら、プロファイル速度を30にする | `write_pos(target)` |
| `dyna_target_extpos_callback` | 拡張位置モード(4)で立ち上げる | `write_pos(target)` |
| `dyna_target_vel_callback` | 速度モード(1)で立ち上げる | `write_vel(target)` |

モードは「そのIDに最初に届いたトピック」で決まります。後から別のトピックを送っても、モードは変わりません。
ID0・1は `__init__` で別のインスタンスとして立ち上げていますが、`id_instance_dict` には入っていません。そのため、ID0・1にトピックを送ると、もう一度立ち上げ直されます。

### `publish_feedback`(10ms周期)

ID0・1の現在速度を読み、角速度に換算します。ID1は取り付けの向きが逆なので、符号を反転します。

$$
V_r = k \cdot \text{vel}_{0}, \qquad V_l = -\,k \cdot \text{vel}_{1} \quad [\text{rad/s}]
$$

元のコメントには「rps」とありましたが、係数 $k$ は rpm → rad/s の換算なので、単位は rad/s です。
`DynaFeedback` の `data[0]` に $V_r$、`data[1]` に $V_l$ を入れてpublishします。

### `main`

`rclpy.init` → ノード生成 → `spin` → `destroy_node` → `shutdown` を行います。

---

## dyna_handler_node_v2.py

ノード名:`dyna_handler_node`(yamlのノード名と一致)

### パラメータ

| 名前 | 既定値 | 内容 |
|---|---|---|
| `port_name` | `/dev/ttyUSB0` | シリアルポート |
| `motor_ids` | `[0, 0]` | 立ち上げるIDの一覧 |
| `motors.id<N>.operating_mode` | 3 | ID Nの動作モード |
| `motors.id<N>.profile_vel` | 0 | ID Nのプロファイル速度(0 = 制限なし) |
| `motors.id<N>.profile_accel` | 0 | ID Nのプロファイル加速度(読み込むが書き込まない) |

### `__init__`

1. `motor_ids` の各IDについて、パラメータを宣言して読み込みます。
2. `dxl_controller(port, id, mode)` で立ち上げ(トルクOFF → モード設定 → トルクON)、プロファイル速度を書き込みます。
3. 1台ごとに10ms待ちます。
4. 3つのトピックを購読します。
5. `/feedback` のパブリッシャーを作ります(publishはしていません)。

### コールバック

| コールバック | 処理 |
|---|---|
| `dyna_target_pos_callback` | IDが立ち上げ済みなら `write_pos(target)`。未登録のIDは無視 |
| `dyna_target_extpos_callback` | 同上(位置と同じ処理。拡張位置のオフセットは `write_pos` の中で足される) |
| `dyna_target_vel_callback` | IDが立ち上げ済みなら `write_vel(target)` |

1件ごとにDynamixelへ書き込み、応答を待ちます(`write4ByteTxRx`)。台数が多いと、1回の指令に時間がかかります。

---

## dyna_handler_sync_node.py(推奨)

ノード名:`dyna_handler_node`(yamlのノード名と一致)

リポジトリ直下の `README.md` の「4.5 Dynamixelの送り方」に合わせて作り直した版です。**最新の目標値を保存し続け、定期的にSyncWriteで送り直します。** 1回のトピックが届かなかったり、Dynamixelが再起動してトルクが切れたりしても、自動で元に戻ります。

### 設定(モジュール定数)

| 定数 | 値 | 内容 |
|---|---|---|
| `CHECK_PERIOD` | 0.01 s | 送信が必要かを確認する周期 |
| `RESEND_PERIOD` | 0.05 s | 新しい目標がなくても送り直す周期(20 Hz) |
| `TORQUE_PERIOD` | 1.0 s | トルクONを送り直す周期 |
| `INIT_WAIT` | 0.01 s | 起動時、1台立ち上げるごとの待ち時間 |
| `DEFAULT_*` | – | ROSパラメータの既定値(下表) |

### パラメータ

| 名前 | 既定値 | 内容 |
|---|---|---|
| `port_name` | `/dev/ttyUSB0` | シリアルポート |
| `motor_ids` | `[1, 2]` | 立ち上げるIDの一覧 |
| `motors.id<N>.operating_mode` | 3 | ID Nの動作モード |
| `motors.id<N>.profile_vel` | 200 | ID Nのプロファイル速度 |
| `motors.id<N>.profile_accel` | 50 | ID Nのプロファイル加速度 |

### 構成

| クラス | 役割 |
|---|---|
| `DynaSyncSender` | IDごとの最新の目標値を持ち、いつ送るかを判断してSyncWriteで送る(ROSに依存しない) |
| `DynaHandler` | ROS 2ノード。パラメータの読み込み、トピックの購読、タイマーを担当し、`DynaSyncSender` を呼ぶ |

ROSに依存する部分としない部分を分けているので、`DynaSyncSender` はROS 2なしでもテストできます。

### `DynaSyncSender`

| 属性 | 内容 |
|---|---|
| `controllers` | ID → `dxl_controller` の辞書 |
| `port_owner` | SyncWriteの送信に使う `dxl_controller`(どれでもよいので最初の1台) |
| `pos_targets` | ID → 最新の目標位置(送っても消さない) |
| `vel_targets` | ID → 最新の目標速度(送っても消さない) |
| `dirty` | 新しい目標が届いて、まだ送っていないかどうか |
| `last_send` | 最後に送った時刻 |

| メソッド | 処理 |
|---|---|
| `set_pos(id, target)` | 立ち上げ済みのIDなら目標位置を保存し、`dirty = True` にする。未登録なら `False` を返す |
| `set_vel(id, target)` | 同上(目標速度) |
| `update(now)` | `dirty` か、前回の送信から `RESEND_PERIOD` 以上たっていれば `send_targets` を呼ぶ |
| `send_targets()` | 保存している全IDの目標位置を1回のSyncWrite(アドレス116)で、目標速度を1回のSyncWrite(アドレス104)で送る |
| `send_torque_on()` | 全IDにトルクON(アドレス64 = 1)を1回のSyncWriteで送る |
| `stop_velocity()` | 目標速度を持つ全IDを0にして送る |

送るタイミングは次のとおりです。

| 状況 | 送信 |
|---|---|
| 新しい目標が届いた | 次の確認(最大10 ms後)ですぐ送る |
| 目標が届かない | 50 msごとに、保存している値を送り直す |
| 10 msの間に同じIDへ複数の目標が届いた | 最後の値だけを送る |

目標位置と目標速度は、モーターごとに片方だけを使う想定です。拡張位置モード(4)のIDでは、`add_sync_param_pos` の中で起動時の原点オフセットが足されます。

### `DynaHandler`

| メソッド | 処理 |
|---|---|
| `__init__()` | パラメータを読み、`init_motors` で立ち上げ、3つのトピックを購読し、2つのタイマー(`CHECK_PERIOD`、`TORQUE_PERIOD`)を作る |
| `init_motors(port, motor_ids)` | IDごとにモード・プロファイル速度・加速度を設定して立ち上げ(トルクOFF → モード → トルクON)、辞書を返す |
| `pos_cb(msg)` | `/dyna_target_pos` と `/dyna_target_extpos` を受け、`set_pos` を呼ぶ。未登録のIDは警告(1秒に1回まで) |
| `vel_cb(msg)` | `/dyna_target_vel` を受け、`set_vel` を呼ぶ |
| `on_check_timer()` | `update(time.monotonic())` を呼ぶ |
| `on_torque_timer()` | `send_torque_on()` を呼ぶ |

コールバックとタイマーは、標準のシングルスレッドのexecutorで順番に実行されます。そのため、目標の保存と送信が同時に起きることはありません。

### `main`

`spin` 中の Ctrl+C を捕まえ、`finally` で **速度モードのモーターに速度0を送ってから** ノードを破棄します。位置モードのモーターは、最後の目標位置で止まります。

### バスの負荷

| 台数・ボーレート | SyncWrite 1回 | 20 Hzで送り直すとき | 新しい目標が100 Hzで届き続けるとき |
|---|---|---|---|
| 12台、115200 bps | 約6.4 ms | 約13 % | 約64 % |
| 12台、1 Mbps | 約0.74 ms | 約1.5 % | 約7.4 % |

115200 bpsのままで目標を高い頻度で流すと、負荷が大きくなります。Dynamixel本体を1 Mbpsに設定できていれば、`dyna_lib.py` の `BAUDRATE` も1000000に合わせてください。

### 旧版からの変更点

| 項目 | 旧版 | 新版 |
|---|---|---|
| 送った後の目標 | バッファを空にする(1回しか送らない) | 残しておき、50 msごとに送り直す |
| 新しい目標への反応 | 10 ms以内 | 10 ms以内(同じ) |
| トルクON | 起動時の1回だけ | 1秒ごとに送り直す |
| 未登録のID | 黙って無視 | 警告を出して無視 |
| 終了時 | 何も送らない | 速度モードのモーターに0を送る |

---

## 設定ファイル `config/dyna_params.yaml`

```yaml
dyna_handler_node:
  ros__parameters:
    motor_ids: [0,1,2,3,4,5,6,7,8,9,10,11]
    motors:
      id0: {operating_mode: 1}
      ...
```

| ID | operating_mode | profile_vel | profile_accel |
|---|---|---|---|
| 0, 1 | 1(速度) | 既定値 | 既定値 |
| 2, 3 | 4(拡張位置) | 既定値 | 既定値 |
| 4, 7, 10 | 3(位置) | 50 | 50 |
| 5, 6, 8, 9, 11 | 3(位置) | 既定値 | 既定値 |

「既定値」は、v2では 0 / 0、syncノードでは 200 / 50 です。

起動例:

```bash
ros2 run ah_ros2_dynamixel dyna_handler_sync_node --ros-args \
  --params-file install/ah_ros2_dynamixel/share/ah_ros2_dynamixel/config/dyna_params.yaml
```

## 使う前の準備(README.mdより)

USBシリアル変換(U2D2など)の遅延を減らすため、low_latency を有効にします。

```bash
sudo setserial /dev/ttyUSB0 low_latency
```

## 注意点

送り方(定期送信・周期・通信設定)の全体方針は、リポジトリ直下の `README.md` の「4. PC側の送り方の方針」にまとめています。

- `dyna_lib.py` の `BAUDRATE` は115200です。readmeの「1000000に設定してある」と一致していないので、Dynamixel側の設定を確認してください。
- ポートは全インスタンスで1つを共有します。複数のU2D2(複数ポート)を同時には使えません。
- v2・syncでは、`/feedback` へのpublishは行いません。
- 初版とv2は、1回しか送らない旧方式のまま残しています。使うのはsyncノードにしてください。
- v2の既定の `motor_ids` は `[0, 0]` で、ID0を2回立ち上げます。yamlを渡さずに起動したときに注意してください。
