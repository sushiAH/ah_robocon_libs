import os
import sys
import time

import can

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "../..")
sys.path.insert(0, os.path.join(ROOT, "ros2/ah_python_lib_ros_pkg"))
sys.path.insert(0, os.path.join(ROOT, "tools/pid_tuner"))
sys.path.insert(0, os.path.join(ROOT, "tests/pid_tuner"))
from ah_python_lib import ah_python_can as ahcan
from can_io import CURRENT_POT_ADDR, CURRENT_VEL_ADDR, read_value
from fake_board import FakeBoard

DC_ID = 0x010
DJI_ID = 0x020
DC_VEL_GAIN = (180.0, 6900.0, 0.0)
DC_FF_GAIN = (201.0, 5.3)
GOAL_PERIOD = 0.02
CONFIG_PERIOD = 1.0
READ_TIMEOUT = 0.005
VEL_TOLERANCE = 0.05
DROP_RATE = 0.3


def open_bus(channel: str):
    """PC側のCANバスを開く"""
    return can.Bus(interface="virtual", channel=channel)


def send_config(bus, can_id: int):
    """1モーター分のゲイン・前送り・速度モードを送る"""
    ahcan.set_vel_pid_gain(can_id, DC_VEL_GAIN[0], DC_VEL_GAIN[1], DC_VEL_GAIN[2], bus)
    ahcan.set_ff_gain(can_id, DC_FF_GAIN[0], DC_FF_GAIN[1], bus)
    ahcan.set_enc_vel_mode(can_id, bus)


def keep_sending(bus, goals: dict, seconds: float):
    """README 4章の方針どおり、目標を GOAL_PERIOD ごと、設定を CONFIG_PERIOD ごとに送り続け、送ったフレーム数を返す"""
    frames = 0
    end = time.monotonic() + seconds
    next_config = time.monotonic()
    while time.monotonic() < end:
        if time.monotonic() >= next_config:
            for can_id in goals:
                send_config(bus, can_id)
                frames += 4
            next_config += CONFIG_PERIOD
        for can_id in goals:
            ahcan.set_goal_vel(can_id, goals[can_id], bus)
            frames += 1
        time.sleep(GOAL_PERIOD)
    return frames


def send_once(bus, goals: dict):
    """以前のROS 2のやり方(Actionで1回だけ送る)で、設定と目標を1回ずつ送る"""
    for can_id in goals:
        send_config(bus, can_id)
        ahcan.set_goal_vel(can_id, goals[can_id], bus)


def count_tracking(board, goals: dict, base_id: int):
    """本当の速度が目標に追従しているモーターの数を数えて表示する"""
    ok = 0
    for can_id in goals:
        _, vel = board.true_state(can_id - base_id)
        good = abs(vel - goals[can_id]) <= VEL_TOLERANCE * max(1.0, abs(goals[can_id]))
        print(f"    {can_id:#05x} 目標 {goals[can_id]:+.2f} rps → 本当の速度 {vel:+.3f} rps")
        ok += int(good)
    return ok


def stop_all(bus, ids: list):
    """全モーターに停止モードを送る"""
    for can_id in ids:
        ahcan.set_stop_mode(can_id, bus)


def scenario_drive_4_motors():
    """足回りの4モーターに別々の速度を送り続け、ID通りに各モーターが追従するかを確かめる"""
    board = FakeBoard("sys_drive", "dc", DC_ID)
    board.start()
    bus = open_bus("sys_drive")
    goals = {0x010: 1.0, 0x011: -0.5, 0x012: 0.8, 0x013: 0.0}
    try:
        frames = keep_sending(bus, goals, 1.5)
        ok = count_tracking(board, goals, DC_ID)
        stop_all(bus, list(goals))
    finally:
        bus.shutdown()
        board.stop()
    print(f"    送ったフレーム {frames}(1.5 秒、約 {frames / 1.5:.0f} フレーム/秒)")
    return ok == len(goals)


def run_loss_case(send_func, label: str):
    """フレームを30%落とすボードで、送り方ごとに何台のモーターが目標で回ったかを数える"""
    board = FakeBoard("sys_loss_" + label, "dc", DC_ID, DROP_RATE)
    board.start()
    bus = open_bus("sys_loss_" + label)
    goals = {0x010: 1.0, 0x011: 1.0, 0x012: 1.0, 0x013: 1.0}
    try:
        send_func(bus, goals)
        time.sleep(1.0)
        print(f"  [{label}] 受信 {board.received} フレーム、うち落とした {board.dropped}")
        ok = count_tracking(board, goals, DC_ID)
        stop_all(bus, list(goals))
        time.sleep(0.05)
    finally:
        bus.shutdown()
        board.stop()
    return ok


def resend_for_loss_test(bus, goals: dict):
    """取りこぼし試験用に、送り続ける方式で5秒(設定を5回送るまで)送る"""
    keep_sending(bus, goals, 5.0)


def send_once_with_resend(bus, goals: dict):
    """ライブラリの送り直し(start_resend)を有効にして、設定と目標を1回ずつ送り、5秒待つ"""
    ahcan.start_resend(bus)
    send_once(bus, goals)
    time.sleep(5.0)


def scenario_frame_loss():
    """フレームの30%が届かないとき、1回送りでは止まるモーターが出て、送り続けるか、ライブラリの送り直しを使えば全部回るかを確かめる"""
    once_ok = run_loss_case(send_once, "1回だけ送る")
    keep_ok = run_loss_case(resend_for_loss_test, "送り続ける")
    try:
        lib_ok = run_loss_case(send_once_with_resend, "1回だけ送る+start_resend")
    finally:
        ahcan.stop_resend()
    print(f"    1回だけ: {once_ok}/4 台、送り続ける: {keep_ok}/4 台、1回だけ+start_resend: {lib_ok}/4 台")
    return keep_ok == 4 and once_ok < 4 and lib_ok == 4


def mixed_bus_loop(bus, seconds: float):
    """DCボードのモーター0に速度、DJIボードのモーター1に位置の目標を送り続ける"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ahcan.set_goal_vel(0x010, 1.0, bus)
        ahcan.set_goal_pos(0x021, 90.0, bus)
        time.sleep(GOAL_PERIOD)


def start_mixed_bus(bus):
    """DCボードのモーター0を速度制御、DJIボードのモーター1を位置制御にする"""
    send_config(bus, 0x010)
    ahcan.set_profile_vel(0x021, 360.0, bus)
    ahcan.set_profile_accel(0x021, 720.0, bus)
    ahcan.set_enc_pos_mode(0x021, bus)


def check_mixed_bus(bus, dc, dji):
    """指令したモーターだけが動き、ほかのモーターと別のボードには影響がないかを確かめる"""
    dc_vel = read_value(bus, 0x010, CURRENT_VEL_ADDR, READ_TIMEOUT)
    dji_pos = read_value(bus, 0x021, 4, READ_TIMEOUT)
    print(f"    DC 0x010 の速度(読み出し)= {dc_vel} rps、DJI 0x021 の角度(読み出し)= {dji_pos}°")
    others = []
    for motor in [1, 2, 3]:
        others.append(abs(dc.true_state(motor)[1]))
    for motor in [0, 2, 3]:
        others.append(abs(dji.true_state(motor)[1]))
    print(f"    指令していない6台の速度の最大 = {max(others):.4f} rps")
    if dc_vel is None or dji_pos is None:
        return False
    return abs(dc_vel - 1.0) < 0.05 and abs(dji_pos - 90.0) < 1.0 and max(others) < 0.01


def scenario_mixed_bus():
    """DCボード(0x010)とDJIボード(0x020)を同じバスにつなぎ、IDの振り分けと読み出しが混ざらないかを確かめる"""
    dc = FakeBoard("sys_mixed", "dc", DC_ID)
    dji = FakeBoard("sys_mixed", "m3508", DJI_ID)
    dc.start()
    dji.start()
    bus = open_bus("sys_mixed")
    try:
        start_mixed_bus(bus)
        mixed_bus_loop(bus, 2.0)
        ok = check_mixed_bus(bus, dc, dji)
        stop_all(bus, [0x010, 0x021])
    finally:
        bus.shutdown()
        dc.stop()
        dji.stop()
    return ok


def scenario_high_id_read():
    """ESP32_ID が 0x100 以上のボードでも、ah_python_can の read_vel・read_pos で値が読めるかを確かめる"""
    board = FakeBoard("sys_high_id", "dc", 0x100)
    board.start()
    bus = open_bus("sys_high_id")
    results = []
    try:
        for _ in range(5):
            results.append(ahcan.read_vel(0x101, bus)[0])
            results.append(ahcan.read_pos(0x101, bus)[0])
            time.sleep(0.01)
    finally:
        bus.shutdown()
        board.stop()
    ok_count = 0
    for result in results:
        if result == 0x101:
            ok_count += 1
    print(f"    0x101 への読み出し {len(results)} 回のうち、正しく返ったのは {ok_count} 回")
    return ok_count >= len(results) - 2


def enter_pot_mode(bus, can_id: int, wait_before_goal: float):
    """範囲制限・ゲイン・プロファイルを送ってポテンショ位置制御に入り、wait_before_goal 秒後に今の角度を目標に送る"""
    ahcan.set_pot_limit(can_id, 1000.0, 2000.0, bus)
    ahcan.set_pos_pid_gain(can_id, 28.0, 98.0, 0.74, bus)
    ahcan.set_ff_gain(can_id, 614.0, 17.6, bus)
    ahcan.set_profile_vel(can_id, 360.0, bus)
    ahcan.set_profile_accel(can_id, 1440.0, bus)
    time.sleep(0.05)
    start = read_value(bus, can_id, CURRENT_POT_ADDR, READ_TIMEOUT)
    ahcan.set_potentio_pos_mode(can_id, bus)
    time.sleep(wait_before_goal)
    now = read_value(bus, can_id, CURRENT_POT_ADDR, READ_TIMEOUT)
    ahcan.set_goal_pos(can_id, now, bus)
    return start, now


def hold_goal(bus, can_id: int, goal: float, seconds: float):
    """目標角度を送り続け、最後にポテンショの角度を読んで返す"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ahcan.set_goal_pos(can_id, goal, bus)
        time.sleep(GOAL_PERIOD)
    return read_value(bus, can_id, CURRENT_POT_ADDR, READ_TIMEOUT)


def scenario_pot_mechanism():
    """ポテンショ位置制御に入っても目標が来るまで動かず、範囲外の目標でも範囲の手前で止まり、壊れないかを確かめる"""
    board = FakeBoard("sys_pot", "dc_pot", DC_ID)
    board.set_pot(1500.0, 1.0)
    board.start()
    bus = open_bus("sys_pot")
    try:
        start, before_goal = enter_pot_mode(bus, 0x010, 0.1)
        at_high = hold_goal(bus, 0x010, 2600.0, 4.0)
        at_mid = hold_goal(bus, 0x010, 1200.0, 3.0)
        ahcan.set_stop_mode(0x010, bus)
        broken, low, high = board.pot_report()
    finally:
        bus.shutdown()
        board.stop()
    print(f"    モードに入ってから目標を送るまでの0.1秒で {start}° → {before_goal}°")
    print(f"    目標2600°(範囲外)→ {at_high}°、目標1200° → {at_mid}°、動いた範囲 {low:.1f}〜{high:.1f}°、壊れた = {broken}")
    if broken or at_high is None or at_mid is None:
        return False
    if start is None or before_goal is None or abs(before_goal - start) > 1.0:
        return False
    return high < 2010.0 and abs(at_high - 2000.0) < 5.0 and abs(at_mid - 1200.0) < 3.0


def frame_bits(data_bytes: int):
    """標準IDのデータフレーム1つのビット数(ビットスタッフィングを平均1割増しとして、フレーム間の3ビットを含む)"""
    return int((44 + 8 * data_bytes) * 1.1) + 3


def scenario_bus_load():
    """ボード3枚×4モーターに 50 Hz で目標、1 Hz で設定を送ったときのCANバスの使用率を見積もる"""
    motors = 12
    goal_rate = motors / GOAL_PERIOD
    config_rate = motors * 5 / CONFIG_PERIOD
    read_rate = 4 / 0.01
    bits = (goal_rate + config_rate) * frame_bits(5) + read_rate * (frame_bits(1) + frame_bits(4))
    load = bits / 1_000_000 * 100.0
    print(f"    目標 {goal_rate:.0f} + 設定 {config_rate:.0f} フレーム/秒、GUIの読み出し(100 Hz×4台){read_rate * 2:.0f} フレーム/秒")
    print(f"    バスの使用率の見積もり = {load:.1f} %(1 Mbps)")
    resend_rate = motors * (1.0 / 0.05) + motors * 6 / 1.0
    resend_load = resend_rate * frame_bits(5) / 1_000_000 * 100.0
    print(f"    start_resend の送り直しだけ(ノードが何も送らないとき)= {resend_rate:.0f} フレーム/秒、{resend_load:.1f} %")
    print(f"    (ノードが50 Hzで送っている間は送り直しは足されないので、合計は上の見積もりを超えない)")
    return load < 50.0 and resend_load < 10.0


class FakePort:

    def __init__(self, name: str):
        """Dynamixelのかわりに、送ったパケットを記録するだけの偽のシリアルポート"""
        self.name = name
        self.sent = []
        self.is_using = False
        self.baudrate = 0

    def openPort(self):
        """常に成功する"""
        return True

    def setBaudRate(self, baud: int):
        """常に成功する"""
        return True

    def clearPort(self):
        """何もしない"""
        return None

    def writePort(self, packet):
        """送ったパケットを記録する"""
        self.sent.append(list(packet))
        return len(packet)

    def readPort(self, length: int):
        """返事はしない"""
        return []

    def setPacketTimeout(self, length: int):
        """何もしない"""
        return None

    def setPacketTimeoutMillis(self, msec: float):
        """何もしない"""
        return None

    def isPacketTimeout(self):
        """すぐタイムアウトにする"""
        return True

    def getBytesAvailable(self):
        """受信なし"""
        return 0


def install_ros_stubs():
    """ROS 2がない環境でも読み込めるよう、rclpy とメッセージ型の最小限の偽物を登録する"""
    import types
    rclpy = types.ModuleType("rclpy")
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    rclpy.node = node_mod
    msg_pkg = types.ModuleType("dyna_interfaces")
    msg_mod = types.ModuleType("dyna_interfaces.msg")
    msg_mod.DynaTarget = object
    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = node_mod
    sys.modules["dyna_interfaces"] = msg_pkg
    sys.modules["dyna_interfaces.msg"] = msg_mod


def decode_sync_write(packet):
    """Protocol 2.0 の SyncWrite(0x83)から、アドレスとIDごとの値を取り出す(ほかの命令ならNone)"""
    if packet[7] != 0x83:
        return None
    params = packet[8:-2]
    addr = params[0] + params[1] * 256
    size = params[2] + params[3] * 256
    values = {}
    pos = 4
    while pos < len(params):
        values[params[pos]] = int.from_bytes(bytes(params[pos + 1:pos + 1 + size]), "little", signed=True)
        pos += 1 + size
    return addr, values


def collect_sync(port):
    """記録したパケットのうち SyncWrite だけを解読して返し、記録を空にする"""
    result = []
    for packet in port.sent:
        decoded = decode_sync_write(packet)
        if decoded is not None:
            result.append(decoded)
    port.sent.clear()
    return result


def make_dyna_sender():
    """偽のポートで、ID 1・2(位置)と3(速度)のモーターと DynaSyncSender を立ち上げる"""
    install_ros_stubs()
    sys.path.insert(0, os.path.join(ROOT, "ros2/ah_ros2_dynamixel"))
    from ah_python_lib import dyna_lib
    from ah_ros2_dynamixel import dyna_handler_sync_node as node_mod
    dyna_lib.PortHandler = FakePort
    dyna_lib.dxl_controller.portHandler = None
    controllers = {}
    modes = {1: 3, 2: 3, 3: 1}
    for dxl_id in modes:
        controllers[dxl_id] = dyna_lib.dxl_controller("/dev/null", dxl_id, modes[dxl_id])
    port = dyna_lib.dxl_controller.portHandler
    port.sent.clear()
    return node_mod.DynaSyncSender(controllers), port


def scenario_dynamixel_sync():
    """Dynamixelの目標が、1回の SyncWrite にまとめて送られ、再送周期ごとに送り直されるかを確かめる"""
    sender, port = make_dyna_sender()
    sender.set_pos(1, 2048)
    sender.set_pos(2, 1000)
    sender.set_vel(3, -50)
    first = sender.update(0.10)
    packets_first = collect_sync(port)
    skipped = not sender.update(0.11)
    resent = sender.update(0.16)
    packets_resent = collect_sync(port)
    unknown = sender.set_vel(9, 10)
    print(f"    新しい目標で送った: {first}、SyncWrite {packets_first}")
    print(f"    10 ms後は送らない: {skipped}、50 ms後に送り直した: {resent}({len(packets_resent)} パケット)、未登録IDは受け付けない: {not unknown}")
    expected = [(116, {1: 2048, 2: 1000}), (104, {3: -50})]
    return first and packets_first == expected and skipped and resent and packets_resent == expected and not unknown


class FakeSerial:

    def __init__(self, data: bytes):
        """決まったバイト列を、read(n) で少しずつ返す偽のシリアルポート"""
        self.data = data
        self.pos = 0

    def read(self, n: int):
        """最大 n バイトを返す(残りがなければ空)"""
        chunk = self.data[self.pos:self.pos + n]
        self.pos += len(chunk)
        return chunk

    def remaining(self):
        """まだ読んでいないバイト数を返す"""
        return len(self.data) - self.pos


def make_feedback_packet(stamp: int):
    """feedback_s3 と同じ形(ヘッダ0xAA、時刻、浮動小数9個、XORチェックサム)のパケットを作る"""
    import struct
    body = struct.pack("<BI9f", 0xAA, stamp, 1.0, 0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.5, -0.5)
    checksum = 0
    for value in body:
        checksum ^= value
    return body + bytes([checksum])


def make_feedback_stream():
    """正しいパケットの間に、ゴミと壊れたパケットを混ぜたバイト列を作る"""
    stream = bytearray()
    stream += bytes([0x01, 0xAA, 0x02])
    for stamp in range(1, 11):
        packet = bytearray(make_feedback_packet(stamp))
        if stamp == 4:
            packet[10] ^= 0xFF
        stream += packet
    return bytes(stream)


def scenario_feedback_stream():
    """IMU・計測輪の受信で、ゴミや壊れたパケットを読み飛ばし、正しいパケットだけを受け取れるかを確かめる"""
    from ah_python_lib import recv_feedback
    ser = FakeSerial(make_feedback_stream())
    stamps = []
    calls = 0
    while ser.remaining() > 0 and calls < 1000:
        packet = recv_feedback.receive_packet("<BI9fB", ser)
        calls += 1
        if packet is not None:
            stamps.append(packet[1])
    wrong = []
    for stamp in stamps:
        if stamp < 1 or stamp > 10 or stamp == 4:
            wrong.append(stamp)
    print(f"    受け取った時刻 {stamps}(正しい9個のうち {len(stamps)} 個)、壊れた値を受け取った = {wrong}")
    return len(wrong) == 0 and len(stamps) >= 8


def gui_wait(app, seconds: float):
    """GUIのイベントを処理しながら待つ"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.005)


def operate_gui(app, gui, board):
    """ゲインを入れて速度制御でトルクONにし、1 rpsを指令してから Esc で止める"""
    gui.vel_gain_box.p_spin.setValue(DC_VEL_GAIN[0])
    gui.vel_gain_box.i_spin.setValue(DC_VEL_GAIN[1])
    gui.vel_gain_box.applied.emit()
    gui.mode_combo.setCurrentText(gui_module().MODE_VEL_ENC)
    gui.torque_button.click()
    gui_wait(app, 0.3)
    gui.vel_row.slider.setValue(100)
    gui_wait(app, 2.0)
    running = board.true_state(0)[1]
    label = gui.vel_label.text()
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    QTest.keyClick(gui, Qt.Key.Key_Escape)
    gui_wait(app, 1.0)
    stopped = board.true_state(0)[1]
    return running, label, stopped, gui.vel_gain_box.i_spin.value()


GUI_FF = (201.25, 5.769)


def operate_gui_ff(app, gui, board):
    """前送りの欄に値を入れて「送る」、次に「0にする」を押し、それぞれ模擬ボードの係数を読む"""
    gui.ff_box.vel_spin.setValue(GUI_FF[0])
    gui.ff_box.acc_spin.setValue(GUI_FF[1])
    gui.ff_box.applied.emit()
    gui_wait(app, 0.3)
    sent = board.ff_gains(0)
    sent_text = gui.ff_box.sent_label.text()
    gui.ff_box.cleared.emit()
    gui_wait(app, 0.3)
    cleared = board.ff_gains(0)
    return sent, sent_text, cleared, gui.ff_box.sent_label.text()


def gui_module():
    """CAN調整GUIのモジュールを読み込み、仮想CANを使うように設定して返す"""
    sys.path.insert(0, os.path.join(ROOT, "tools/can_gui"))
    import can_gui
    can_gui.CAN_INTERFACE = "virtual"
    can_gui.CAN_CHANNEL = "sys_gui"
    return can_gui


def scenario_gui():
    """CAN調整GUIを画面なしで動かし、ゲイン・モード・速度指令・Escでの停止・前送りの送信と0にするが模擬ボードに届くかを確かめる"""
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    os.environ["QT_LOGGING_RULES"] = "qt.qpa.*=false"
    try:
        from PySide6.QtWidgets import QApplication
    except ImportError:
        print("    SKIP: PySide6 がないので、GUIの確認は省きます")
        return True
    can_gui = gui_module()
    board = FakeBoard("sys_gui", "dc", DC_ID)
    board.start()
    app = QApplication.instance()
    if app is None:
        app = QApplication(sys.argv)
    gui = can_gui.MotorGui()
    gui.show()
    try:
        gui_wait(app, 0.5)
        running, label, stopped, i_gain = operate_gui(app, gui, board)
        sent, sent_text, cleared, cleared_text = operate_gui_ff(app, gui, board)
    finally:
        gui.close()
        gui_wait(app, 0.3)
        board.stop()
    print(f"    入れたIゲイン {DC_VEL_GAIN[1]} → GUIに入った値 {i_gain}")
    print(f"    1 rps 指令中の本当の速度 {running:.3f} rps(画面の表示 {label})、Esc後 {stopped:.3f} rps")
    print(f"    前送りを送る → ボードの係数 {sent[0]:.3f}, {sent[1]:.3f}(画面: {sent_text})")
    print(f"    0にする → ボードの係数 {cleared[0]:.3f}, {cleared[1]:.3f}(画面: {cleared_text})")
    ff_ok = abs(sent[0] - GUI_FF[0]) < 1e-3 and abs(sent[1] - GUI_FF[1]) < 1e-3 and cleared == (0.0, 0.0)
    return abs(running - 1.0) < 0.05 and abs(stopped) < 0.05 and i_gain == DC_VEL_GAIN[1] and ff_ok


MIXED_DRIVERS = [0, 0, 1, 1]
MIXED_POLARITY = [1.0, -1.0, 1.0, -1.0]


def setup_mixed_board(board, bus):
    """モーター0・1をCytron、2・3をIBT-2にし、1と3はモーターの線を逆につないだことにして、回転方向の設定で直す(エンコーダーはそのまま)"""
    for motor in range(4):
        board.set_driver(motor, MIXED_DRIVERS[motor])
        board.set_polarity(motor, MIXED_POLARITY[motor])
    ahcan.set_motor_rot_dir(0x011, 1, bus)
    ahcan.set_motor_rot_dir(0x013, 1, bus)


def scenario_mixed_drivers():
    """CytronとIBT-2を1枚のボードで混ぜ、線が逆のモーターも回転方向の設定で正しく速度制御できるかを確かめる"""
    board = FakeBoard("sys_drivers", "dc", DC_ID)
    board.start()
    bus = open_bus("sys_drivers")
    goals = {0x010: 1.0, 0x011: -0.6, 0x012: 0.8, 0x013: -1.2}
    try:
        setup_mixed_board(board, bus)
        keep_sending(bus, goals, 1.5)
        print("    ドライバ: Cytron, Cytron(線が逆), IBT-2, IBT-2(線が逆)")
        ok = count_tracking(board, goals, DC_ID)
        stop_all(bus, list(goals))
    finally:
        bus.shutdown()
        board.stop()
    return ok == len(goals)

SCENARIOS = [
    ("足回り4モーターの速度制御", scenario_drive_4_motors),
    ("CytronとIBT-2の混在", scenario_mixed_drivers),
    ("通信の取りこぼしと送り直し", scenario_frame_loss),
    ("DC・DJIの2枚を同じバスに", scenario_mixed_bus),
    ("ID 0x100以上での読み出し", scenario_high_id_read),
    ("ポテンショの機構の範囲制限", scenario_pot_mechanism),
    ("CANバスの使用率", scenario_bus_load),
    ("DynamixelのSyncWrite", scenario_dynamixel_sync),
    ("IMU・計測輪の受信", scenario_feedback_stream),
    ("CAN調整GUI", scenario_gui),
]


def main():
    """すべての場面を順に実行し、合否をまとめて表示する"""
    failures = []
    for name, func in SCENARIOS:
        print("=====", name, "=====")
        if func():
            print("PASS", name)
            continue
        print("FAIL", name)
        failures.append(name)
    print("failures:", len(failures), failures)
    sys.exit(len(failures))


if __name__ == "__main__":
    main()
