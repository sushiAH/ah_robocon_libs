#!/usr/bin/env python3
import os
import sys
import threading
import time

import pyqtgraph as pg
from PySide6.QtCore import Qt, QThread, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (QApplication, QDialog, QFileDialog, QHBoxLayout, QLabel, QMainWindow, QMessageBox,
                               QPlainTextEdit, QPushButton, QScrollArea, QTabWidget, QVBoxLayout, QWidget)

from can_io import open_bus, read_value, send_gains
from gui_fields import SettingsForm, load_settings, save_settings
from pid_tuner import make_config, run_tuning
from progress import PROGRESS, TuningCancelled, check_cancel, request_cancel
from range_motion import RangeSafetyError

SETTINGS_PATH = "./pid_tuner_settings.json"
POLL_MS = 50
HAND_POLL_SECONDS = 0.1
PLOT_MAX_POINTS = 5000
RESULT_IMAGES = ["open_loop.png", "verify_velocity.png", "verify_position.png"]
COLOR_VALUE = "#2ecc71"
COLOR_COMMAND = "#f1c40f"
DISABLED_STYLE = " QPushButton:disabled { background-color: #555555; color: #999999; }"
START_STYLE = ("QPushButton { background-color: #27ae60; color: white; font-size: 16px; font-weight: bold; padding: 8px; }"
               + DISABLED_STYLE)
CANCEL_STYLE = ("QPushButton { background-color: #c0392b; color: white; font-size: 16px; font-weight: bold; padding: 8px; }"
                + DISABLED_STYLE)
WARNING_TEXT = ("CAN調整GUI(can_gui)と同時に使わないでください(読み出しの返信を取り違えます)。"
                "Escキーでいつでも中止できます")


class TunerThread(QThread):
    finished_ok = Signal(object)
    failed = Signal(str)
    hand_requested = Signal()
    hand_position = Signal(float)

    def __init__(self, cfg, lines: list):
        """調整(run_tuning)を別のスレッドで動かす"""
        super().__init__()
        self.cfg = cfg
        self.lines = lines
        self.hand_done = threading.Event()

    def run(self):
        """調整を最後まで行い、結果か中止の理由を知らせる"""
        try:
            result = run_tuning(self.cfg, self.hand_move, self.lines)
        except TuningCancelled as err:
            self.failed.emit("中止しました(" + str(err) + ")")
            return
        except RangeSafetyError as err:
            self.failed.emit("安全のため中止しました:" + str(err))
            return
        except Exception as err:
            self.failed.emit(f"エラーで止まりました:{type(err).__name__}: {err}")
            return
        self.finished_ok.emit(result)

    def hand_move(self, bus, cfg, addr: int):
        """手で動かすダイアログを出してもらい、OKが押されるまで今の位置を知らせ続ける"""
        self.hand_done.clear()
        self.hand_requested.emit()
        while not self.hand_done.is_set():
            check_cancel()
            value = read_value(bus, cfg.can_id, addr, cfg.read_timeout)
            if value is not None:
                self.hand_position.emit(value)
            time.sleep(HAND_POLL_SECONDS)


class HandMoveDialog(QDialog):

    def __init__(self, parent, cfg):
        """手で機構を中央付近まで動かしてもらうダイアログ(今の位置を表示する)"""
        super().__init__(parent)
        self.setWindowTitle("手で動かしてください")
        self.position_label = QLabel("今の位置: ---")
        self.position_label.setStyleSheet("font-size: 24px; font-weight: bold;")
        text = QLabel(f"モーターには力を入れていません。\n手で機構を範囲({cfg.range_min:g}〜{cfg.range_max:g})の"
                      "中央付近まで動かしてから「OK」を押してください。")
        ok_button = QPushButton("OK(動かした)")
        cancel_button = QPushButton("中止")
        buttons = QHBoxLayout()
        buttons.addWidget(ok_button)
        buttons.addWidget(cancel_button)
        layout = QVBoxLayout(self)
        layout.addWidget(text)
        layout.addWidget(self.position_label)
        layout.addLayout(buttons)
        ok_button.clicked.connect(self.accept)
        cancel_button.clicked.connect(self.reject)

    def show_position(self, value: float):
        """今の位置を表示する"""
        self.position_label.setText(f"今の位置: {value:.1f}")


class ResultPanel(QWidget):

    def __init__(self):
        """結果(summary.txt とグラフ)を表示する欄と、結果を使うボタンを作る"""
        super().__init__()
        self.summary = QPlainTextEdit()
        self.summary.setReadOnly(True)
        self.images = QTabWidget()
        self.send_button = QPushButton("選んだゲインをモーターに送る")
        self.copy_button = QPushButton("コード例をコピー")
        self.folder_button = QPushButton("結果のフォルダを開く")
        buttons = QHBoxLayout()
        buttons.addWidget(self.send_button)
        buttons.addWidget(self.copy_button)
        buttons.addWidget(self.folder_button)
        layout = QVBoxLayout(self)
        layout.addLayout(buttons)
        layout.addWidget(self.summary, 1)
        layout.addWidget(self.images, 2)
        self.set_ready(False)

    def set_ready(self, ready: bool):
        """結果を使うボタンを押せるかどうかを変える"""
        self.send_button.setEnabled(ready)
        self.copy_button.setEnabled(ready)

    def show_result(self, out_dir: str):
        """結果のフォルダの summary.txt とグラフを表示する"""
        path = os.path.join(out_dir, "summary.txt")
        text = ""
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                text = f.read()
        self.summary.setPlainText(text)
        self.images.clear()
        for name in RESULT_IMAGES:
            self.add_image(os.path.join(out_dir, name), name)
        for name in sorted(os.listdir(out_dir)):
            if name.startswith("trial_position_") and name.endswith(".png"):
                self.add_image(os.path.join(out_dir, name), name)

    def add_image(self, path: str, title: str):
        """グラフの画像があれば、タブとして足す"""
        if not os.path.exists(path):
            return
        label = QLabel()
        label.setPixmap(QPixmap(path).scaledToWidth(700, Qt.TransformationMode.SmoothTransformation))
        scroll = QScrollArea()
        scroll.setWidget(label)
        self.images.addTab(scroll, title)

    def code_text(self):
        """summary.txt の [コード例] の行を取り出す"""
        code = []
        for line in self.summary.toPlainText().split("\n"):
            if line.strip().startswith("ahcan."):
                code.append(line.strip())
        return "\n".join(code)


class TunerWindow(QMainWindow):

    def __init__(self):
        """設定の欄・進み具合・グラフ・ログ・結果を並べた画面を作る"""
        super().__init__()
        self.setWindowTitle("PIDゲイン自動調整ツール")
        self.resize(1400, 900)
        self.base_cfg = make_config()
        self.thread = None
        self.lines = []
        self.shown_lines = 0
        self.result_cfg = None
        self.result_gains = None
        self.hand_dialog = None
        self.build_ui()
        self.form.load(self.base_cfg)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(POLL_MS)
        self.shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.shortcut.activated.connect(self.cancel)

    def build_ui(self):
        """左に設定、右に操作・進み具合・グラフ・ログ・結果を置く"""
        central = QWidget()
        root = QHBoxLayout(central)
        root.addWidget(self.build_left(), 0)
        root.addLayout(self.build_right(), 1)
        self.setCentralWidget(central)

    def build_left(self):
        """設定の欄と、設定の読み込み・保存・目安の値のボタンを作る"""
        self.form = SettingsForm()
        scroll = QScrollArea()
        scroll.setWidget(self.form)
        scroll.setWidgetResizable(True)
        preset_button = QPushButton("モーターの種類の目安の値を入れる")
        load_button = QPushButton("設定を読み込む")
        save_button = QPushButton("設定を保存")
        preset_button.clicked.connect(self.apply_preset)
        load_button.clicked.connect(self.load_file)
        save_button.clicked.connect(self.save_file)
        left = QWidget()
        left.setFixedWidth(470)
        layout = QVBoxLayout(left)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(scroll, 1)
        layout.addWidget(preset_button)
        files = QHBoxLayout()
        files.addWidget(load_button)
        files.addWidget(save_button)
        layout.addLayout(files)
        return left

    def build_right(self):
        """開始・中止ボタン、段階の表示、試験中のグラフ、ログと結果のタブを作る"""
        self.start_button = QPushButton("調整を開始")
        self.start_button.setStyleSheet(START_STYLE)
        self.cancel_button = QPushButton("中止(Esc)")
        self.cancel_button.setStyleSheet(CANCEL_STYLE)
        self.start_button.clicked.connect(self.start)
        self.cancel_button.clicked.connect(self.cancel)
        warning = QLabel(WARNING_TEXT)
        warning.setWordWrap(True)
        warning.setStyleSheet("color: #e67e22;")
        self.stage_label = QLabel("待機中")
        self.stage_label.setStyleSheet("font-size: 20px; font-weight: bold;")
        self.plot = pg.PlotWidget()
        self.plot.addLegend(offset=(10, 5))
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.value_curve = self.plot.plot(pen=pg.mkPen(COLOR_VALUE, width=2), name="測定値")
        self.command_curve = self.plot.plot(pen=pg.mkPen(COLOR_COMMAND, width=2, style=Qt.PenStyle.DashLine), name="指令")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.result = ResultPanel()
        self.result.send_button.clicked.connect(self.send_result)
        self.result.copy_button.clicked.connect(self.copy_code)
        self.result.folder_button.clicked.connect(self.open_folder)
        self.tabs = QTabWidget()
        self.tabs.addTab(self.log, "ログ")
        self.tabs.addTab(self.result, "結果")
        buttons = QHBoxLayout()
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.cancel_button)
        layout = QVBoxLayout()
        layout.addLayout(buttons)
        layout.addWidget(warning)
        layout.addWidget(self.stage_label)
        layout.addWidget(self.plot, 1)
        layout.addWidget(self.tabs, 2)
        self.set_running(False)
        return layout

    def set_running(self, running: bool):
        """調整中かどうかで、ボタンと設定の欄の押せる・押せないを変える"""
        self.start_button.setEnabled(not running)
        self.cancel_button.setEnabled(running)
        self.form.setEnabled(not running)
        if running:
            self.result.set_ready(False)

    def read_form(self):
        """入力欄から設定を作る(読めなければ、知らせてNoneを返す)"""
        try:
            return self.form.read(self.base_cfg)
        except ValueError as err:
            QMessageBox.warning(self, "設定の誤り", str(err))
            return None

    def start(self):
        """入力欄の設定で、調整を別のスレッドで始める"""
        cfg = self.read_form()
        if cfg is None:
            return
        self.lines = []
        self.shown_lines = 0
        self.log.clear()
        self.tabs.setCurrentWidget(self.log)
        self.result_cfg = cfg
        self.result_gains = None
        self.thread = TunerThread(cfg, self.lines)
        self.thread.finished_ok.connect(self.on_finished)
        self.thread.failed.connect(self.on_failed)
        self.thread.hand_requested.connect(self.on_hand_requested)
        self.thread.hand_position.connect(self.on_hand_position)
        self.set_running(True)
        self.stage_label.setText("開始")
        self.thread.start()

    def cancel(self):
        """調整の中止を求める(範囲を決めた調整では、ブレーキをかけてから停止する)"""
        if self.thread is None or not self.thread.isRunning():
            return
        request_cancel()
        self.close_hand_dialog()
        self.stage_label.setText("中止しています…")

    def on_hand_requested(self):
        """手で動かすダイアログを出す"""
        self.hand_dialog = HandMoveDialog(self, self.result_cfg)
        self.hand_dialog.accepted.connect(self.on_hand_accepted)
        self.hand_dialog.rejected.connect(self.cancel)
        self.hand_dialog.show()

    def on_hand_position(self, value: float):
        """ダイアログの今の位置を更新する"""
        if self.hand_dialog is not None:
            self.hand_dialog.show_position(value)

    def on_hand_accepted(self):
        """OKが押されたので、調整を先に進める"""
        self.hand_dialog = None
        if self.thread is not None:
            self.thread.hand_done.set()

    def close_hand_dialog(self):
        """手で動かすダイアログが出ていれば閉じる"""
        if self.hand_dialog is None:
            return
        dialog = self.hand_dialog
        self.hand_dialog = None
        dialog.blockSignals(True)
        dialog.close()

    def on_finished(self, result: tuple):
        """調整が終わったので、結果を表示する"""
        _, gains, _ = result
        self.result_gains = gains
        self.finish_common("終了しました")
        self.result.set_ready(True)
        self.tabs.setCurrentWidget(self.result)

    def on_failed(self, message: str):
        """調整が途中で止まったので、理由を表示する"""
        self.finish_common(message)
        self.tabs.setCurrentWidget(self.log)

    def finish_common(self, message: str):
        """調整が終わったとき(成功・中止とも)の後片付けをする"""
        self.close_hand_dialog()
        self.poll()
        self.stage_label.setText(message)
        self.log.appendPlainText("\n" + message)
        self.set_running(False)
        if os.path.isdir(self.result_cfg.output_dir):
            self.result.show_result(self.result_cfg.output_dir)

    def poll(self):
        """段階・ログ・試験中のグラフを、調整のスレッドから読んで更新する"""
        stage, rec, addr = PROGRESS.snapshot()
        if self.thread is not None and self.thread.isRunning() and stage != "":
            self.stage_label.setText("段階:" + stage)
        while self.shown_lines < len(self.lines):
            self.log.appendPlainText(self.lines[self.shown_lines])
            self.shown_lines += 1
        if rec is None:
            return
        count = min(len(rec.t), len(rec.value), len(rec.command))
        start = max(0, count - PLOT_MAX_POINTS)
        self.value_curve.setData(rec.t[start:count], rec.value[start:count])
        self.command_curve.setData(rec.t[start:count], rec.command[start:count])
        self.plot.setTitle(rec.name + unit_text(addr))

    def apply_preset(self):
        """選ばれているモーターの種類の目安の値を入れる"""
        self.form.apply_preset(self.form.motor_type())
        self.statusBar().showMessage(self.form.motor_type() + " の目安の値を入れました")

    def load_file(self):
        """設定をJSONファイルから読み込む"""
        path, _ = QFileDialog.getOpenFileName(self, "設定を読み込む", SETTINGS_PATH, "JSON (*.json)")
        if path == "":
            return
        try:
            self.form.load(load_settings(self.base_cfg, path))
        except (OSError, ValueError, TypeError) as err:
            QMessageBox.warning(self, "読み込めません", str(err))
            return
        self.statusBar().showMessage(path + " を読み込みました")

    def save_file(self):
        """入力欄の設定をJSONファイルに保存する"""
        cfg = self.read_form()
        if cfg is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, "設定を保存", SETTINGS_PATH, "JSON (*.json)")
        if path == "":
            return
        save_settings(cfg, path)
        self.statusBar().showMessage(path + " に保存しました")

    def send_result(self):
        """選んだゲイン(と前送り)を、もう一度モーターに送る"""
        if self.result_gains is None or self.result_cfg is None:
            return
        bus = open_bus(self.result_cfg.can_interface, self.result_cfg.can_channel)
        try:
            send_gains(bus, self.result_cfg.can_id, self.result_gains)
        finally:
            bus.shutdown()
        self.statusBar().showMessage("選んだゲインをモーターに送りました")

    def copy_code(self):
        """summary.txt のコード例をクリップボードにコピーする"""
        QApplication.clipboard().setText(self.result.code_text())
        self.statusBar().showMessage("コード例をコピーしました")

    def open_folder(self):
        """結果のフォルダを開く"""
        cfg = self.result_cfg
        if cfg is None:
            cfg = self.base_cfg
        QDesktopServices.openUrl(QUrl.fromLocalFile(os.path.abspath(cfg.output_dir)))

    def closeEvent(self, event):
        """調整中なら中止して、止まるのを待ってから閉じる"""
        if self.thread is not None and self.thread.isRunning():
            request_cancel()
            self.thread.wait()
        event.accept()


def unit_text(addr: int):
    """記録しているアドレスから、グラフの題につける単位を返す"""
    if addr == 4:
        return "(位置 [deg]、試験を始めた位置からの変化)"
    if addr == 5:
        return "(速度 [rps])"
    return ""


def main():
    """ゲイン自動調整ツールの画面を起動する"""
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = TunerWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
