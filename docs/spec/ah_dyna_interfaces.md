# ah_dyna_interfaces 仕様書

> パッケージは `ros2/ah_dyna_interfaces/` にあります。

## 概要

`ah_ros2_dynamixel-` のノードが使う、ROS 2の自作メッセージを定義するパッケージです。
ビルドすると、Python・C++から `dyna_interfaces.msg.DynaTarget` などとして使えるようになります。

| ファイル | 内容 |
|---|---|
| `msg/DynaTarget.msg` | Dynamixelへの目標値 |
| `msg/DynaFeedback.msg` | Dynamixelからのフィードバック |
| `CMakeLists.txt` | メッセージを生成するビルド設定 |
| `package.xml` | パッケージ情報と依存関係 |

**リポジトリ名は `ah_dyna_interfaces` ですが、パッケージ名は `dyna_interfaces` です。** コードの `import` やビルドのコマンドでは、パッケージ名を使います。

## メッセージ

### DynaTarget

| フィールド | 型 | 範囲 | 内容 |
|---|---|---|---|
| `id` | uint8 | 0〜255 | 対象のDynamixelのID |
| `target` | int32 | −2147483648〜2147483647 | 目標値(Dynamixelの生の単位) |

`target` の単位は、トピックによって変わります(`docs/spec/ah_ros2_dynamixel.md` 参照)。

| トピック | 単位(Xシリーズ) |
|---|---|
| `/dyna_target_pos` | 位置。1回転 = 4096(約0.088 deg/単位)。0〜4095 |
| `/dyna_target_extpos` | 拡張位置。1回転 = 4096。起動時の位置からの相対値 |
| `/dyna_target_vel` | 速度。1単位 = 0.229 rpm |

### DynaFeedback

| フィールド | 型 | 内容 |
|---|---|---|
| `id` | uint8 | 対象のID |
| `data` | float32[2] | 長さ2の固定長配列 |

`ah_ros2_dynamixel-` の初版ノード(`dyna_handler_node.py`)では、`data[0]` に右(ID0)、`data[1]` に左(ID1)の角速度[rad/s]を入れて `/feedback` に送っています。`id` は設定していないので、0のままです。

固定長配列なので、Pythonでは `msg.data[0] = …` のように添字で書き込めます。長さを変えることはできません。

## ビルド設定

### CMakeLists.txt

| 設定 | 内容 |
|---|---|
| `project(dyna_interfaces)` | パッケージ名 |
| `find_package(ament_cmake)` | ROS 2のビルドツール |
| `find_package(rosidl_default_generators)` | `.msg` からコードを生成するツール |
| `find_package(action_msgs)` | アクション用(このパッケージでは使っていない) |
| `rosidl_generate_interfaces(...)` | `msg/DynaFeedback.msg` と `msg/DynaTarget.msg` を生成する |
| `ament_export_dependencies(rosidl_default_runtime)` | 使う側に、実行時の依存を伝える |
| `BUILD_TESTING` の部分 | 自動生成されたリンター設定(著作権チェックとcpplintを無効化) |

### package.xml

| タグ | 値 |
|---|---|
| `name` | `dyna_interfaces` |
| `buildtool_depend` | `ament_cmake`、`rosidl_default_generators` |
| `depend` | `action_msgs` |
| `exec_depend` | `rosidl_default_runtime` |
| `member_of_group` | `rosidl_interface_packages`(メッセージ定義パッケージの印) |

## 使い方

```bash
cd ~/ros2_ws
colcon build --packages-select dyna_interfaces
source install/setup.bash
ros2 interface show dyna_interfaces/msg/DynaTarget
```

トピックに手で目標値を送る例です(ID3を位置2048へ)。

```bash
ros2 topic pub --once /dyna_target_pos dyna_interfaces/msg/DynaTarget "{id: 3, target: 2048}"
```

Pythonからは次のように使います。

```python
from dyna_interfaces.msg import DynaTarget

msg = DynaTarget()
msg.id = 3
msg.target = 2048
```

## 注意点

- `action_msgs` への依存は使われていないので、`CMakeLists.txt` と `package.xml` から外せます。外しても動作は変わりません。
- `ah_ros2_dynamixel` の `package.xml` には、`dyna_interfaces` への依存が書かれていません。`colcon build` でまとめてビルドするとき、ビルドの順番が保証されないので、`<depend>dyna_interfaces</depend>` を追加しておくと確実です。
- `CMakeLists.txt` の `#` コメントは、`ros2 pkg create` が自動で作ったものなので、そのまま残しています(テストファイルや `setup.py` と同じ扱い)。
