# ah_ether_libraries_for_esp32 仕様書

> ライブラリは `firmware/lib/esp32_w5500/` にあります。

## 概要

ESP32に、SPI接続のEthernetチップ **W5500** をつないで、PCと有線LAN(UDP)で通信するためのライブラリです。
CANの代わりに有線LANでPCとつなぐ場合を想定しています。

PC側の相手は `ah_python_lib_ros_pkg` の `ah_python_ether.py` です(`docs/spec/ah_python_lib_ros_pkg.md` 参照)。

| ファイル | 内容 |
|---|---|
| `esp32_w5500/esp32_w5500.h` | パケット構造体2つと関数の宣言 |
| `esp32_w5500/esp32_w5500.cpp` | W5500の初期化、UDPの受信・送信 |

### 現在の状態

このライブラリは、**通信路(初期化・受信・送信)だけ** を提供しています。次の部分はまだありません。

- 受け取った `RxPacket` を、コントロールテーブル(`ah_pid_esp` の共有変数)に書き込む処理
- このライブラリを使う `setup()`/`loop()` の例
- 送信パケット `TxPacket` の中身(現在は `uint32_t imu_data` が1つだけの仮の形)

### 依存

| ライブラリ | 用途 |
|---|---|
| `Ethernet_Generic` | W5500ドライバ(`Ethernet`、`EthernetUDP`) |
| `SPI.h` | W5500との通信 |
| `ah_control_table.h`、`ah_pid_esp.h` | includeしているが、現在は使っていない |
| `WiFi.h` | includeしているが、現在は使っていない |

## コンパイル時の設定(`esp32_w5500.cpp` の先頭)

`Ethernet_Generic` の動作を決めるマクロです。**`#include <Ethernet_Generic.h>` より前に** 書く必要があります。

| マクロ | 値 | 意味 |
|---|---|---|
| `USE_ETHERNET_GENERIC` | true | `Ethernet_Generic` ライブラリを使う |
| `USE_W5500` | true | チップとしてW5500を選ぶ |
| `BOARD_SPI_CLOCK` | 20000000 | SPIクロック 20 MHz |

元のコメントによると、20 MHz はブレッドボードでも安定しやすい値として選んだものです。基板にはんだ付けしてノイズ対策ができていれば、30 MHz 程度まで上げられます。

## ネットワーク設定

| 項目 | 値 |
|---|---|
| ESP32のIPアドレス | `192.168.10.<esp32_id>` |
| サブネットマスク | `255.255.255.0` |
| ゲートウェイ・DNS | ESP32自身のIPアドレス(ルーターを使わない直結・同一LANを想定) |
| MACアドレス | `DE:AD:BE:EF:FE:<esp32_id>` |
| ESP32の待ち受けポート | 8888 |
| PCの受信ポート | 12345 |
| W5500のCSピン | GPIO5 |

`esp32_id` は、IPアドレスの最後の数字とMACアドレスの最後の1バイトに使われます。そのため、1〜254の範囲で、ボードごとに別の値にしてください。
PCは同じネットワーク(`192.168.10.x`)のアドレスに設定しておく必要があります。

SPIのSCK・MISO・MOSIのピンは指定していないので、ESP32の既定のVSPIピン(SCK=18、MISO=19、MOSI=23)が使われます。

## パケット形式

どちらも `__attribute__((packed))` で詰め物(パディング)をなくした構造体です。ESP32はリトルエンディアンなので、バイト列もリトルエンディアンになります。

### RxPacket(PC → ESP32、12バイト)

| オフセット | 型 | 名前 | 内容 |
|---|---|---|---|
| 0 | uint32 | `motor_id` | モーター番号 |
| 4 | uint32 | `table_addr` | コントロールテーブルのアドレス(`ah_control_table.h`) |
| 8 | uint32 | `target` | 書き込む値 |

PC側の `udp_send` は `struct.pack("<III", motor_id, table_addr, data)` で、この形のパケットを作ります。
CAN版のように1000倍して整数にする決まりは、UDP版ではまだ決まっていません。また、型が符号なしなので、負の値をそのままは送れません(Python側でエラーになります)。

### TxPacket(ESP32 → PC、4バイト)

| オフセット | 型 | 名前 | 内容 |
|---|---|---|---|
| 0 | uint32 | `imu_data` | 仮の項目 |

## 関数

### `void init_w5500(int esp32_id, EthernetUDP *udp)`

1. MACアドレス `DE:AD:BE:EF:FE:<esp32_id>` と、IPアドレス `192.168.10.<esp32_id>` を作ります。
2. `Ethernet.init(5)` で、CSピンをGPIO5にします。
3. `Ethernet.begin(mac, ip, ip, ip, subnet)` で開始します。引数の順は (MAC, IP, DNS, ゲートウェイ, サブネット) です。DNSとゲートウェイには自分のIPを入れています。
4. W5500が見つからなければ(`EthernetNoHardware`)、「W5500 not found! Check wiring.」をシリアルに出し、そこで止まります(1msごとに待ち続ける)。
5. `udp->begin(8888)` で、UDPの待ち受けを始めます。

### `bool receive_packet(EthernetUDP *udp, RxPacket *packet)`

受信したUDPパケットを1つ処理します。待ちはしません(届いていなければすぐ戻る)。

| 状況 | 処理 | 戻り値 |
|---|---|---|
| パケットが届いていない | 何もしない | false |
| サイズが12バイトでない | 最大256バイトを読み捨てる | false |
| サイズが12バイト | `packet` に12バイトをそのまま書き込む | true |

サイズの照合は、`parsePacket()` が返すパケット長と `sizeof(RxPacket)`(12)を比べて行っています。
256バイトを超える不正なパケットの残りは、次の `parsePacket()` のときにライブラリ側で捨てられます。

### `void send_packet(TxPacket *packet, EthernetUDP *udp, const char *pc_ip)`

`pc_ip`(文字列、例 `"192.168.10.100"`)のポート12345へ、`TxPacket` の4バイトをUDPで送ります。
`beginPacket` → `write` → `endPacket` の順で呼びます。送信の成否は確認していません。

## 使い方(想定)

```cpp
EthernetUDP udp;
RxPacket rx;

void setup()
{
    init_w5500(10, &udp);
}

void loop()
{
    if (receive_packet(&udp, &rx)) {
        // rx.motor_id, rx.table_addr, rx.target に応じて共有変数へ書き込む
    }
}
```

`receive_packet` は待たずに戻るので、ループやFreeRTOSタスクの中で繰り返し呼びます。

## 注意点

- **GPIO5の重複**:W5500のCSにGPIO5を使います。`ah_esp32_can`(CAN版)はCANのTXにGPIO5を使うので、同じ基板でCANと有線LANを両方使うことはできません。
- **SPIの重複**:`ah_esp32_25625`(DJIモーター版)のMCP2515も、同じSPIピン(18、19、23)を使います。CSピンが別(MCP2515はGPIO17)なので配線上は共有できますが、2つのライブラリが別々にSPIの設定をする点に注意が必要です。
- **ブロッキング**:W5500が見つからないと、`init_w5500` から戻りません。
- **受信の確認**:UDPは届いたかどうかの確認をしません。指令が抜けても再送されないので、定期的に送り直す使い方が向いています。
