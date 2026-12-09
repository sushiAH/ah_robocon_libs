#!/usr/bin/env python3
import math
import queue
import sys
import time
from collections import deque

import can
import pyqtgraph as pg
from PySide6.QtCore import QRegularExpression, Qt, QThread, QTimer, Signal
from PySide6.QtGui import QKeySequence, QRegularExpressionValidator, QShortcut
from PySide6.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QGridLayout, QGroupBox,
                               QHBoxLayout, QLabel, QLineEdit, QMainWindow, QPushButton, QSlider, QVBoxLayout, QWidget)

from ah_python_lib import ah_python_can as ahcan

CAN_INTERFACE = "socketcan"
CAN_CHANNEL = "can0"
CAN_BITRATE = 1000000
DEFAULT_CAN_ID = 0x010

CURRENT_POS_ADDR = 4
CURRENT_VEL_ADDR = 5
READ_TIMEOUT = 0.01
LATE_REPLY_GUARD = 0.01
POLL_INTERVAL = 0.005
MODE_SWITCH_WAIT = 0.05
PID_PERIOD_WAIT = 0.02

GRAPH_SECONDS = 10.0
GRAPH_REFRESH_MS = 33
MAX_SAMPLES = 3000

POS_LIMIT = 10000.0
VEL_LIMIT = 3.0
PWM_LIMIT = 1000.0
GAIN_MAX = 100000.0
PROFILE_MAX = 1000000.0

MODE_POS_ENC = "位置制御(エンコーダー)"
MODE_POS_POT = "位置制御(ポテンショ)"
MODE_VEL_ENC = "速度制御(エンコーダー)"
MODE_PWM = "PWM直接出力"
MODE_AIR = "エア"
MODE_LIST = [MODE_POS_ENC, MODE_POS_POT, MODE_VEL_ENC, MODE_PWM, MODE_AIR]
MODE_KIND = {MODE_POS_ENC: "pos", MODE_POS_POT: "pos", MODE_VEL_ENC: "vel", MODE_PWM: "pwm", MODE_AIR: "air"}
MODE_SETTER = {
    MODE_POS_ENC: ahcan.set_enc_pos_mode,
    MODE_POS_POT: ahcan.set_potentio_pos_mode,
    MODE_VEL_ENC: ahcan.set_enc_vel_mode,
    MODE_PWM: ahcan.set_pwm_mode,
    MODE_AIR: ahcan.set_air_mode,
}

COLOR_POS = "#2ecc71"
COLOR_VEL = "#e67e22"
COLOR_GOAL = "#f1c40f"
COLOR_BG = "#1e1e1e"

STYLE_SHEET = """
QWidget { font-size: 13px; }
QGroupBox { font-weight: bold; border: 1px solid #555; border-radius: 6px; margin-top: 10px; padding-top: 6px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
QFrame#monitor { background-color: #1e1e1e; border-radius: 6px; }
QLabel[class="tile_title"] { color: #aaaaaa; font-size: 12px; }
QLabel[class="tile_value"] { font-family: Consolas, monospace; font-size: 26px; font-weight: bold; }
"""
TORQUE_ON_STYLE = "QPushButton { background-color: #c0392b; color: white; font-size: 16px; font-weight: bold; padding: 10px; }"
TORQUE_OFF_STYLE = "QPushButton { background-color: #27ae60; color: white; font-size: 16px; font-weight: bold; padding: 10px; }"


def make_spin(minimum: float, maximum: float, decimals: int, suffix: str):
    """範囲・小数桁・単位を設定したスピンボックスを作る"""
    spin = QDoubleSpinBox()
    spin.setRange(minimum, maximum)
    spin.setDecimals(decimals)
    spin.setSuffix(suffix)
    spin.setKeyboardTracking(False)
    return spin


def make_tile(title: str, color: str):
    """モニタ用のタイトルと数値ラベルの組を作る"""
    title_label = QLabel(title)
    title_label.setProperty("class", "tile_title")
    value_label = QLabel("---")
    value_label.setProperty("class", "tile_value")
    value_label.setStyleSheet("color: " + color + ";")
    return title_label, value_label


def format_value(value, unit: str):
    """数値を小数2桁と単位の文字列にする(値がなければ---)"""
    if value is None:
        return "---"
    return f"{value:.2f} {unit}"


class CanWorker(QThread):
    sample_received = Signal(float, object, object)
    goal_aligned = Signal(float)
    status_message = Signal(str)

    def __init__(self, bus):
        """送信待ちの指令キューと読み出し対象IDを用意する"""
        super().__init__()
        self.bus = bus
        self.commands = queue.Queue()
        self.running = True
        self.can_id = DEFAULT_CAN_ID
        self.start_time = time.monotonic()

    def push(self, func, args: list):
        """ah_python_canの関数と引数を送信キューに積む"""
        self.commands.put((func, args))

    def push_wait(self, seconds: float):
        """指定秒数だけ送信を止める指令をキューに積む"""
        self.commands.put((None, [seconds]))

    def run(self):
        """指令の送信と現在値の読み出しを交互に繰り返す"""
        while self.running:
            self.process_commands()
            self.poll_current_values()
            time.sleep(POLL_INTERVAL)
        self.process_commands()

    def process_commands(self):
        """キューに溜まった指令を順番にすべて送信する"""
        while True:
            try:
                command = self.commands.get_nowait()
            except queue.Empty:
                return
            self.execute(command)

    def execute(self, command: tuple):
        """指令を1つ実行する(関数がNoneなら待機する)"""
        func, args = command
        if func is None:
            time.sleep(args[0])
            return
        try:
            func(*args, self.bus)
        except can.CanError as error:
            self.status_message.emit("送信エラー: " + str(error))

    def flush_receive_queue(self):
        """受信キューに残っている古いフレームを捨てる"""
        while self.bus.recv(timeout=0.0) is not None:
            pass

    def discard_late_reply(self):
        """タイムアウト後に遅れて届く返信を待って捨て、次の読み出しと取り違えないようにする"""
        time.sleep(LATE_REPLY_GUARD)
        self.flush_receive_queue()

    def request_value(self, can_id: int, addr: int):
        """読み出し要求を送り、同じIDからの返信だけを待って値を返す"""
        self.flush_receive_queue()
        if addr == CURRENT_POS_ADDR:
            ahcan.send_read_pos_instruction(can_id, self.bus)
        else:
            ahcan.send_read_vel_instruction(can_id, self.bus)
        deadline = time.monotonic() + READ_TIMEOUT
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.discard_late_reply()
                return None
            reply_id, value = ahcan.receive_frame(remaining, self.bus)
            if reply_id == can_id:
                return value / 1000.0

    def poll_current_values(self):
        """現在位置と現在速度を読み出してGUIへ送る"""
        can_id = self.can_id
        try:
            pos = self.request_value(can_id, CURRENT_POS_ADDR)
            vel = self.request_value(can_id, CURRENT_VEL_ADDR)
        except (can.CanError, IndexError) as error:
            self.status_message.emit("受信エラー: " + str(error))
            return
        self.sample_received.emit(time.monotonic() - self.start_time, pos, vel)

    def align_goal_to_current(self, can_id: int, bus):
        """PIDが1周期回るのを待って現在位置を読み、それを目標位置として送る"""
        time.sleep(PID_PERIOD_WAIT)
        pos = self.request_value(can_id, CURRENT_POS_ADDR)
        if pos is None:
            self.status_message.emit("現在位置を読めませんでした。目標位置は0のままです")
            return
        ahcan.set_goal_pos(can_id, pos, bus)
        self.goal_aligned.emit(pos)

    def stop(self):
        """ループを止め、残りの指令を送り終えるまで待つ"""
        self.running = False
        self.wait()


class ControlRow(QWidget):
    committed = Signal(float)

    def __init__(self, title: str, unit: str, limit: float, decimals: int, scale: int):
        """スピンボックスとスライダーが連動する目標値の入力行を作る"""
        super().__init__()
        self.scale = scale
        self.spin = make_spin(-limit, limit, decimals, " " + unit)
        self.spin.setFixedWidth(130)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(int(-limit * scale), int(limit * scale))
        layout = QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(QLabel(title), 0, 0, 1, 2)
        layout.addWidget(self.spin, 1, 0)
        layout.addWidget(self.slider, 1, 1)
        self.slider.valueChanged.connect(self.on_slider_changed)
        self.slider.sliderReleased.connect(self.on_slider_released)
        self.spin.valueChanged.connect(self.on_spin_changed)

    def on_slider_changed(self, value: int):
        """スライダーの値をスピンボックスに写し、ドラッグ中でなければ送信する"""
        self.spin.blockSignals(True)
        self.spin.setValue(value / self.scale)
        self.spin.blockSignals(False)
        if not self.slider.isSliderDown():
            self.committed.emit(self.spin.value())

    def on_slider_released(self):
        """スライダーを離したときに値を送信する"""
        self.committed.emit(self.spin.value())

    def on_spin_changed(self, value: float):
        """スピンボックスの確定値をスライダーに写して送信する"""
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * self.scale))
        self.slider.blockSignals(False)
        self.committed.emit(value)

    def set_value(self, value: float):
        """送信せずに表示だけを変える"""
        self.spin.blockSignals(True)
        self.slider.blockSignals(True)
        self.spin.setValue(value)
        self.slider.setValue(round(value * self.scale))
        self.spin.blockSignals(False)
        self.slider.blockSignals(False)


class GainBox(QGroupBox):
    applied = Signal()

    def __init__(self, title: str):
        """P・I・Dの入力欄と適用ボタンを持つグループを作る"""
        super().__init__(title)
        self.p_spin = make_spin(0.0, GAIN_MAX, 3, "")
        self.i_spin = make_spin(0.0, GAIN_MAX, 3, "")
        self.d_spin = make_spin(0.0, GAIN_MAX, 3, "")
        button = QPushButton("適用")
        layout = QGridLayout(self)
        layout.addWidget(QLabel("P"), 0, 0)
        layout.addWidget(self.p_spin, 0, 1)
        layout.addWidget(QLabel("I"), 0, 2)
        layout.addWidget(self.i_spin, 0, 3)
        layout.addWidget(QLabel("D"), 0, 4)
        layout.addWidget(self.d_spin, 0, 5)
        layout.addWidget(button, 1, 0, 1, 6)
        button.clicked.connect(self.applied)

    def values(self):
        """入力中のP・I・Dゲインを返す"""
        return self.p_spin.value(), self.i_spin.value(), self.d_spin.value()


class FeedforwardBox(QGroupBox):
    applied = Signal()
    cleared = Signal()

    def __init__(self):
        """前送り(DC版)の速度・加速度の係数の入力欄と、送る・0にするボタン、最後に送った値の表示を持つグループを作る"""
        super().__init__("前送り(DC版)")
        self.vel_spin = make_spin(0.0, GAIN_MAX, 3, " PWM/rps")
        self.acc_spin = make_spin(0.0, GAIN_MAX, 3, " PWM/(rps/s)")
        send_button = QPushButton("送る")
        zero_button = QPushButton("0にする(前送りなし)")
        self.sent_label = QLabel()
        self.sent_label.setWordWrap(True)
        hint = QLabel("位置制御ではプロファイルが0だと前送りは出ません。DJI版には前送りはありません")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #888888; font-size: 11px;")
        layout = QGridLayout(self)
        layout.addWidget(QLabel("速度"), 0, 0)
        layout.addWidget(self.vel_spin, 0, 1)
        layout.addWidget(QLabel("加速度"), 1, 0)
        layout.addWidget(self.acc_spin, 1, 1)
        layout.addWidget(send_button, 2, 0)
        layout.addWidget(zero_button, 2, 1)
        layout.addWidget(self.sent_label, 3, 0, 1, 2)
        layout.addWidget(hint, 4, 0, 1, 2)
        send_button.clicked.connect(self.applied)
        zero_button.clicked.connect(self.cleared)
        self.show_unknown()

    def values(self):
        """入力中の速度・加速度の前送り係数を返す"""
        return self.vel_spin.value(), self.acc_spin.value()

    def show_sent(self, vel_gain: float, acc_gain: float):
        """このGUIから最後に送った前送りの値を表示する"""
        if vel_gain == 0.0 and acc_gain == 0.0:
            self.sent_label.setText("最後に送った値: 0(前送りなし)")
            return
        self.sent_label.setText(f"最後に送った値: 速度 {vel_gain:g}、加速度 {acc_gain:g}")

    def show_unknown(self):
        """このGUIからまだ送っていないことを表示する(ESP32には前の値が残っていることがある)"""
        self.sent_label.setText("最後に送った値: まだ送っていません(ESP32にはリセット前に送られた値が残っていることがあります)")


class MotorGui(QMainWindow):

    def __init__(self):
        """状態を初期化し、画面を作ってCANに接続する"""
        super().__init__()
        self.setWindowTitle("CAN Motor Control System v3.0")
        self.resize(1280, 960)
        self.bus = None
        self.worker = None
        self.can_id = DEFAULT_CAN_ID
        self.mode = MODE_POS_ENC
        self.torque_on = False
        self.goal_pos = 0.0
        self.goal_vel = 0.0
        self.time_hist = deque(maxlen=MAX_SAMPLES)
        self.pos_hist = deque(maxlen=MAX_SAMPLES)
        self.vel_hist = deque(maxlen=MAX_SAMPLES)
        self.goal_pos_hist = deque(maxlen=MAX_SAMPLES)
        self.goal_vel_hist = deque(maxlen=MAX_SAMPLES)
        self.build_ui()
        self.open_bus()
        self.shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.shortcut.activated.connect(self.emergency_stop)
        self.graph_timer = QTimer(self)
        self.graph_timer.timeout.connect(self.update_graph)
        self.graph_timer.start(GRAPH_REFRESH_MS)
        self.refresh_controls()

    def build_ui(self):
        """左の操作パネルと右のモニタ・グラフを配置する"""
        central = QWidget()
        root = QHBoxLayout(central)
        left = QWidget()
        left.setFixedWidth(390)
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        self.build_config_group(left_layout)
        self.build_gain_groups(left_layout)
        self.build_ff_group(left_layout)
        self.build_profile_group(left_layout)
        self.build_output_group(left_layout)
        left_layout.addStretch()
        right_layout = QVBoxLayout()
        self.build_monitor(right_layout)
        self.build_graphs(right_layout)
        root.addWidget(left)
        root.addLayout(right_layout)
        self.setCentralWidget(central)
        self.statusBar().showMessage("Escキーでいつでも停止できます")

    def build_config_group(self, parent: QVBoxLayout):
        """CAN ID・モード・回転方向の設定欄を作る"""
        group = QGroupBox("設定")
        form = QFormLayout(group)
        self.id_edit = QLineEdit(f"0x{DEFAULT_CAN_ID:03X}")
        self.id_edit.setValidator(QRegularExpressionValidator(QRegularExpression(r"0x[0-9a-fA-F]{1,3}")))
        self.id_edit.editingFinished.connect(self.on_id_edited)
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(MODE_LIST)
        self.mode_combo.currentTextChanged.connect(self.on_mode_changed)
        self.dir_combo = QComboBox()
        self.dir_combo.addItems(["正転 (0)", "反転 (1)"])
        self.dir_combo.currentIndexChanged.connect(self.on_dir_changed)
        form.addRow("CAN ID", self.id_edit)
        form.addRow("モード", self.mode_combo)
        form.addRow("回転方向", self.dir_combo)
        parent.addWidget(group)

    def build_gain_groups(self, parent: QVBoxLayout):
        """位置PIDと速度PIDのゲイン欄を作る"""
        self.pos_gain_box = GainBox("位置PIDゲイン")
        self.vel_gain_box = GainBox("速度PIDゲイン")
        self.pos_gain_box.applied.connect(self.on_pos_gain_applied)
        self.vel_gain_box.applied.connect(self.on_vel_gain_applied)
        parent.addWidget(self.pos_gain_box)
        parent.addWidget(self.vel_gain_box)

    def build_ff_group(self, parent: QVBoxLayout):
        """前送りの係数の欄を作る"""
        self.ff_box = FeedforwardBox()
        self.ff_box.applied.connect(self.on_ff_applied)
        self.ff_box.cleared.connect(self.on_ff_cleared)
        parent.addWidget(self.ff_box)

    def build_profile_group(self, parent: QVBoxLayout):
        """台形プロファイルの最大速度・最大加速度の入力欄を作る"""
        group = QGroupBox("台形プロファイル(位置制御)")
        form = QFormLayout(group)
        self.prof_vel_spin = make_spin(0.0, PROFILE_MAX, 2, " deg/s")
        self.prof_acc_spin = make_spin(0.0, PROFILE_MAX, 2, " deg/s²")
        self.prof_vel_spin.editingFinished.connect(self.on_profile_vel_edited)
        self.prof_acc_spin.editingFinished.connect(self.on_profile_acc_edited)
        form.addRow("最大速度", self.prof_vel_spin)
        form.addRow("最大加速度", self.prof_acc_spin)
        parent.addWidget(group)

    def build_output_group(self, parent: QVBoxLayout):
        """トルクボタンとモードごとの目標値入力欄を作る"""
        group = QGroupBox("出力")
        layout = QVBoxLayout(group)
        self.torque_button = QPushButton()
        self.torque_button.setCheckable(True)
        self.torque_button.toggled.connect(self.on_torque_toggled)
        self.pos_row = ControlRow("目標位置", "deg", POS_LIMIT, 1, 1)
        self.vel_row = ControlRow("目標速度", "rps", VEL_LIMIT, 2, 100)
        self.pwm_row = ControlRow("目標PWM", "", PWM_LIMIT, 0, 1)
        self.air_button = QPushButton("エア OFF")
        self.air_button.setCheckable(True)
        self.pos_row.committed.connect(self.on_pos_goal)
        self.vel_row.committed.connect(self.on_vel_goal)
        self.pwm_row.committed.connect(self.on_pwm_goal)
        self.air_button.toggled.connect(self.on_air_toggled)
        layout.addWidget(self.torque_button)
        layout.addWidget(self.pos_row)
        layout.addWidget(self.vel_row)
        layout.addWidget(self.pwm_row)
        layout.addWidget(self.air_button)
        parent.addWidget(group)

    def build_monitor(self, parent: QVBoxLayout):
        """状態・現在位置・現在速度・目標値を大きく表示する欄を作る"""
        frame = QFrame()
        frame.setObjectName("monitor")
        grid = QGridLayout(frame)
        state_title, self.state_label = make_tile("状態", "#ecf0f1")
        pos_title, self.pos_label = make_tile("現在位置", COLOR_POS)
        vel_title, self.vel_label = make_tile("現在速度", COLOR_VEL)
        goal_title, self.goal_label = make_tile("目標", COLOR_GOAL)
        self.state_label.setStyleSheet("color: #ecf0f1; font-size: 16px;")
        grid.addWidget(state_title, 0, 0)
        grid.addWidget(self.state_label, 1, 0)
        grid.addWidget(pos_title, 0, 1)
        grid.addWidget(self.pos_label, 1, 1)
        grid.addWidget(vel_title, 0, 2)
        grid.addWidget(self.vel_label, 1, 2)
        grid.addWidget(goal_title, 0, 3)
        grid.addWidget(self.goal_label, 1, 3)
        parent.addWidget(frame)

    def build_graphs(self, parent: QVBoxLayout):
        """位置と速度の2段グラフを、時間軸を共有して作る"""
        pg.setConfigOptions(antialias=True)
        self.graph = pg.GraphicsLayoutWidget()
        self.graph.setBackground(COLOR_BG)
        self.pos_plot = self.graph.addPlot(row=0, col=0)
        self.vel_plot = self.graph.addPlot(row=1, col=0)
        self.vel_plot.setXLink(self.pos_plot)
        self.pos_plot.setLabel("left", "位置 [deg]")
        self.vel_plot.setLabel("left", "速度 [rps]")
        self.vel_plot.setLabel("bottom", "時間 [s]")
        self.pos_plot.getAxis("left").enableAutoSIPrefix(False)
        self.vel_plot.getAxis("left").enableAutoSIPrefix(False)
        self.vel_plot.getAxis("bottom").enableAutoSIPrefix(False)
        goal_pen = pg.mkPen(COLOR_GOAL, width=1.5, style=Qt.PenStyle.DashLine)
        self.pos_plot.addLegend(offset=(10, 5))
        self.vel_plot.addLegend(offset=(10, 5))
        self.pos_curve = self.pos_plot.plot(pen=pg.mkPen(COLOR_POS, width=2), name="現在値", connect="finite")
        self.pos_goal_curve = self.pos_plot.plot(pen=goal_pen, name="目標", connect="finite")
        self.vel_curve = self.vel_plot.plot(pen=pg.mkPen(COLOR_VEL, width=2), name="現在値", connect="finite")
        self.vel_goal_curve = self.vel_plot.plot(pen=goal_pen, name="目標", connect="finite")
        self.pos_plot.showGrid(x=True, y=True, alpha=0.3)
        self.vel_plot.showGrid(x=True, y=True, alpha=0.3)
        parent.addWidget(self.graph, stretch=1)

    def open_bus(self):
        """CANバスを開き、通信スレッドを起動する"""
        try:
            self.bus = can.Bus(interface=CAN_INTERFACE, channel=CAN_CHANNEL, bitrate=CAN_BITRATE)
        except (OSError, ValueError, can.CanError) as error:
            self.show_status("CANに接続できません(" + CAN_CHANNEL + "): " + str(error))
            return
        self.worker = CanWorker(self.bus)
        self.worker.can_id = self.can_id
        self.worker.sample_received.connect(self.on_sample)
        self.worker.goal_aligned.connect(self.on_goal_aligned)
        self.worker.status_message.connect(self.show_status)
        self.worker.start()

    def show_status(self, text: str):
        """ステータスバーにメッセージを表示する"""
        self.statusBar().showMessage(text)

    def send(self, func, args: list):
        """指令を通信スレッドに渡す(未接続なら知らせる)"""
        if self.worker is None:
            self.show_status("CAN未接続のため送信できません")
            return
        self.worker.push(func, args)

    def mode_kind(self):
        """現在のモードの種類(pos・vel・pwm・air)を返す"""
        return MODE_KIND[self.mode]

    def on_id_edited(self):
        """CAN IDを切り替える(トルクONなら先に停止する)"""
        try:
            new_id = int(self.id_edit.text(), 16)
        except ValueError:
            self.id_edit.setText(f"0x{self.can_id:03X}")
            return
        if new_id == self.can_id:
            return
        if self.torque_on:
            self.torque_button.setChecked(False)
        self.can_id = new_id
        if self.worker is not None:
            self.worker.can_id = new_id
        self.clear_history()
        self.ff_box.show_unknown()
        self.show_status(f"対象を 0x{new_id:03X} に切り替えました")
        self.refresh_controls()

    def on_mode_changed(self, text: str):
        """モードを切り替える(トルクONならすぐに新しいモードで動かし直す)"""
        self.mode = text
        if self.torque_on:
            self.start_mode()
        self.refresh_controls()

    def on_torque_toggled(self, checked: bool):
        """トルクONで選択中のモードを開始し、OFFで停止モードを送る"""
        self.torque_on = checked
        if checked:
            self.start_mode()
        else:
            self.send(ahcan.set_stop_mode, [self.can_id])
            self.show_status("停止モードを送信しました")
        self.refresh_controls()

    def start_mode(self):
        """停止でリセットしてから、急に動かないよう目標値を整えてモードを開始する"""
        kind = self.mode_kind()
        self.send(ahcan.set_stop_mode, [self.can_id])
        if self.worker is not None:
            self.worker.push_wait(MODE_SWITCH_WAIT)
        if kind == "pwm":
            self.pwm_row.set_value(0.0)
            self.send(ahcan.set_goal_pwm, [self.can_id, 0.0])
        if kind == "air":
            self.air_button.blockSignals(True)
            self.air_button.setChecked(False)
            self.air_button.blockSignals(False)
            self.send(ahcan.set_air, [self.can_id, 0])
        self.send(MODE_SETTER[self.mode], [self.can_id])
        self.start_goal(kind)
        self.show_status(self.mode + " を開始しました")

    def start_goal(self, kind: str):
        """モード開始直後の目標値を、位置は現在位置・速度は0にそろえる"""
        if kind == "pos":
            self.goal_pos = 0.0
            self.pos_row.set_value(0.0)
            if self.worker is not None:
                self.worker.push(self.worker.align_goal_to_current, [self.can_id])
        if kind == "vel":
            self.goal_vel = 0.0
            self.vel_row.set_value(0.0)
            self.send(ahcan.set_goal_vel, [self.can_id, 0.0])

    def refresh_controls(self):
        """モードとトルクの状態に合わせて、入力欄の表示・有効状態とボタンを更新する"""
        kind = self.mode_kind()
        self.pos_row.setVisible(kind == "pos")
        self.vel_row.setVisible(kind == "vel")
        self.pwm_row.setVisible(kind == "pwm")
        self.air_button.setVisible(kind == "air")
        self.pos_row.setEnabled(self.torque_on)
        self.vel_row.setEnabled(self.torque_on)
        self.pwm_row.setEnabled(self.torque_on)
        self.air_button.setEnabled(self.torque_on)
        if self.torque_on:
            self.torque_button.setText("トルク ON(押すと停止 / Esc)")
            self.torque_button.setStyleSheet(TORQUE_ON_STYLE)
            state = "動作中"
        else:
            self.torque_button.setText("トルク OFF(押すと開始)")
            self.torque_button.setStyleSheet(TORQUE_OFF_STYLE)
            state = "停止"
        self.state_label.setText(f"0x{self.can_id:03X}  {state}\n{self.mode}")
        self.update_goal_label()

    def update_goal_label(self):
        """モードに応じた目標値をモニタに表示する"""
        kind = self.mode_kind()
        if kind == "pos":
            self.goal_label.setText(format_value(self.goal_pos, "deg"))
        elif kind == "vel":
            self.goal_label.setText(format_value(self.goal_vel, "rps"))
        elif kind == "pwm":
            self.goal_label.setText(f"{self.pwm_row.spin.value():.0f}")
        else:
            self.goal_label.setText(self.air_button.text())

    def on_pos_goal(self, value: float):
        """目標位置を送信する"""
        if not self.torque_on or self.mode_kind() != "pos":
            return
        self.goal_pos = value
        self.send(ahcan.set_goal_pos, [self.can_id, value])
        self.update_goal_label()

    def on_vel_goal(self, value: float):
        """目標速度を送信する"""
        if not self.torque_on or self.mode_kind() != "vel":
            return
        self.goal_vel = value
        self.send(ahcan.set_goal_vel, [self.can_id, value])
        self.update_goal_label()

    def on_pwm_goal(self, value: float):
        """目標PWMを送信する"""
        if not self.torque_on or self.mode_kind() != "pwm":
            return
        self.send(ahcan.set_goal_pwm, [self.can_id, value])
        self.update_goal_label()

    def on_air_toggled(self, checked: bool):
        """エア出力のON/OFFを送信する"""
        if checked:
            self.air_button.setText("エア ON")
            self.send(ahcan.set_air, [self.can_id, 1])
        else:
            self.air_button.setText("エア OFF")
            self.send(ahcan.set_air, [self.can_id, 0])
        self.update_goal_label()

    def on_dir_changed(self, index: int):
        """回転方向の設定を送信する"""
        self.send(ahcan.set_motor_rot_dir, [self.can_id, index])
        self.show_status("回転方向を送信しました")

    def on_pos_gain_applied(self):
        """位置PIDゲインを送信する"""
        p_gain, i_gain, d_gain = self.pos_gain_box.values()
        self.send(ahcan.set_pos_pid_gain, [self.can_id, p_gain, i_gain, d_gain])
        self.show_status(f"位置PIDゲインを送信しました P={p_gain} I={i_gain} D={d_gain}")

    def on_vel_gain_applied(self):
        """速度PIDゲインを送信する"""
        p_gain, i_gain, d_gain = self.vel_gain_box.values()
        self.send(ahcan.set_vel_pid_gain, [self.can_id, p_gain, i_gain, d_gain])
        self.show_status(f"速度PIDゲインを送信しました P={p_gain} I={i_gain} D={d_gain}")

    def on_ff_applied(self):
        """入力中の前送りの係数を送信する"""
        vel_gain, acc_gain = self.ff_box.values()
        self.send(ahcan.set_ff_gain, [self.can_id, vel_gain, acc_gain])
        self.ff_box.show_sent(vel_gain, acc_gain)
        self.show_status(f"前送りを送信しました 速度={vel_gain} 加速度={acc_gain}")

    def on_ff_cleared(self):
        """前送りの係数を0にして送信する(入力欄も0にする)"""
        self.ff_box.vel_spin.setValue(0.0)
        self.ff_box.acc_spin.setValue(0.0)
        self.send(ahcan.set_ff_gain, [self.can_id, 0.0, 0.0])
        self.ff_box.show_sent(0.0, 0.0)
        self.show_status("前送りを0にしました(前送りなし)")

    def on_profile_vel_edited(self):
        """プロファイル最大速度を送信する"""
        self.send(ahcan.set_profile_vel, [self.can_id, self.prof_vel_spin.value()])
        self.show_status("最大速度を送信しました")

    def on_profile_acc_edited(self):
        """プロファイル最大加速度を送信する"""
        self.send(ahcan.set_profile_accel, [self.can_id, self.prof_acc_spin.value()])
        self.show_status("最大加速度を送信しました")

    def on_goal_aligned(self, value: float):
        """現在位置にそろえた目標位置を入力欄とモニタに反映する"""
        self.goal_pos = value
        self.pos_row.set_value(value)
        self.update_goal_label()

    def on_sample(self, stamp: float, pos, vel):
        """受信した現在値を数値表示と履歴に追加する"""
        self.pos_label.setText(format_value(pos, "deg"))
        self.vel_label.setText(format_value(vel, "rps"))
        if pos is None:
            pos = math.nan
        if vel is None:
            vel = math.nan
        goal_pos = math.nan
        goal_vel = math.nan
        if self.torque_on and self.mode_kind() == "pos":
            goal_pos = self.goal_pos
        if self.torque_on and self.mode_kind() == "vel":
            goal_vel = self.goal_vel
        self.time_hist.append(stamp)
        self.pos_hist.append(pos)
        self.vel_hist.append(vel)
        self.goal_pos_hist.append(goal_pos)
        self.goal_vel_hist.append(goal_vel)

    def update_graph(self):
        """直近の履歴でグラフを描き直す"""
        if len(self.time_hist) == 0:
            return
        times = list(self.time_hist)
        self.pos_curve.setData(times, list(self.pos_hist))
        self.pos_goal_curve.setData(times, list(self.goal_pos_hist))
        self.vel_curve.setData(times, list(self.vel_hist))
        self.vel_goal_curve.setData(times, list(self.goal_vel_hist))
        latest = times[-1]
        self.pos_plot.setXRange(latest - GRAPH_SECONDS, latest, padding=0)

    def clear_history(self):
        """グラフの履歴を消す"""
        self.time_hist.clear()
        self.pos_hist.clear()
        self.vel_hist.clear()
        self.goal_pos_hist.clear()
        self.goal_vel_hist.clear()

    def emergency_stop(self):
        """Escキーでトルクを切って停止する"""
        if self.torque_on:
            self.torque_button.setChecked(False)
            self.show_status("Escキーで停止しました")

    def closeEvent(self, event):
        """停止モードを送ってから通信スレッドとCANバスを閉じる"""
        if self.torque_on:
            self.send(ahcan.set_stop_mode, [self.can_id])
        if self.worker is not None:
            self.worker.stop()
        if self.bus is not None:
            self.bus.shutdown()
        event.accept()


def main():
    """アプリケーションを起動する"""
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE_SHEET)
    gui = MotorGui()
    gui.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
