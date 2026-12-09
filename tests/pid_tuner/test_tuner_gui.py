import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../ros2/ah_python_lib_ros_pkg"))
sys.path.insert(0, os.path.join(HERE, "../../tools/pid_tuner"))
os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ["QT_LOGGING_RULES"] = "qt.qpa.*=false"
from fake_board import FakeBoard

OUTPUT_ROOT = os.path.join(HERE, "result", "gui")
RUN_TIMEOUT = 180.0
RANGE_MAX = 1500.0
HAND_MOVE = 750.0


def wait_events(app, seconds: float):
    """画面のイベントを処理しながら待つ"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.01)


def wait_until(app, func, timeout: float):
    """func が真を返すまで(最大 timeout 秒)画面のイベントを処理しながら待つ"""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if func():
            return True
        time.sleep(0.01)
    return False


def set_field(window, name: str, value):
    """設定の欄に値を入れる"""
    from gui_fields import set_widget
    widget, kind, _ = window.form.widgets[name]
    set_widget(widget, kind, value)


def setup_range_dc(window, channel: str):
    """DCモーター・エンコーダー・範囲0〜1500°の調整の設定を、画面の欄に入れる"""
    set_field(window, "can_interface", "virtual")
    set_field(window, "can_channel", channel)
    set_field(window, "motor_type", "dc")
    window.apply_preset()
    set_field(window, "base_seconds", 0.6)
    set_field(window, "step_seconds", 0.8)
    set_field(window, "verify_pos", 90.0)
    set_field(window, "use_range", True)
    set_field(window, "range_min", 0.0)
    set_field(window, "range_max", RANGE_MAX)
    set_field(window, "output_dir", os.path.join(OUTPUT_ROOT, channel))


def is_idle(window):
    """調整のスレッドが終わったかを返す"""
    return window.thread is not None and not window.thread.isRunning() and window.start_button.isEnabled()


def run_with_hand_move(app, window, board):
    """開始ボタンを押し、手で動かすダイアログが出たら機構を動かしてOKを押し、終わるまで待つ"""
    window.start_button.click()
    if not wait_until(app, has_dialog_for(window), 20.0):
        return False
    board.hand_move(0, HAND_MOVE)
    wait_events(app, 0.3)
    print("  ダイアログの表示:", window.hand_dialog.position_label.text())
    window.hand_dialog.accept()
    return wait_until(app, is_idle_for(window), RUN_TIMEOUT)


class Checker:

    def __init__(self, window, kind: str):
        """wait_until に渡す判定(ダイアログが出たか、終わったか)"""
        self.window = window
        self.kind = kind

    def check(self):
        """判定する"""
        if self.kind == "dialog":
            return self.window.hand_dialog is not None
        return is_idle(self.window)


def has_dialog_for(window):
    """手で動かすダイアログが出たかを調べる関数を返す"""
    return Checker(window, "dialog").check


def is_idle_for(window):
    """調整が終わったかを調べる関数を返す"""
    return Checker(window, "idle").check


def test_full_run(app):
    """画面から範囲を決めた調整を最後まで行い、結果が表示され、機構が範囲を出ないかを確かめる"""
    from pid_tuner_gui import TunerWindow
    board = FakeBoard("gui_full", "dc")
    board.set_mech_range(0, 0.0, RANGE_MAX)
    board.start()
    window = TunerWindow()
    window.show()
    try:
        setup_range_dc(window, "gui_full")
        finished = run_with_hand_move(app, window, board)
    finally:
        broken, low, high = board.mech_report(0)
        window.close()
        board.stop()
    summary = window.result.summary.toPlainText()
    code = window.result.code_text()
    print(f"  終わった = {finished}、段階の表示「{window.stage_label.text()}」、結果の画像 {window.result.images.count()} 枚")
    print(f"  機構が動いた範囲 {low:.1f}〜{high:.1f}°、壊れた = {broken}")
    print("  コード例:", code.replace("\n", " / "))
    return finished and not broken and "選んだゲイン" in summary and "set_pos_pid_gain" in code and \
        window.result.send_button.isEnabled()


def test_cancel(app):
    """調整中に Esc を押すと、すぐ止まり、中止と表示されるかを確かめる(範囲を決めない調整、M3508)"""
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    from pid_tuner_gui import TunerWindow
    board = FakeBoard("gui_cancel", "m3508")
    board.start()
    window = TunerWindow()
    window.show()
    try:
        set_field(window, "can_interface", "virtual")
        set_field(window, "can_channel", "gui_cancel")
        set_field(window, "output_dir", os.path.join(OUTPUT_ROOT, "gui_cancel"))
        window.start_button.click()
        wait_events(app, 1.5)
        QTest.keyClick(window, Qt.Key.Key_Escape)
        pressed = time.monotonic()
        finished = wait_until(app, is_idle_for(window), 10.0)
        took = time.monotonic() - pressed
        wait_events(app, 2.0)
        speed = board.true_state(0)[1]
    finally:
        window.close()
        board.stop()
    print(f"  止まるまで {took:.2f} 秒、表示「{window.stage_label.text()}」、2秒後の速度 {speed:.3f} rps")
    return finished and took < 3.0 and "中止" in window.stage_label.text() and abs(speed) < 0.2


def test_settings_file(app):
    """設定をファイルに保存して読み込み直すと、同じ値に戻るかを確かめる"""
    from gui_fields import load_settings, save_settings
    from pid_tuner_gui import TunerWindow
    window = TunerWindow()
    set_field(window, "range_max", 1234.5)
    set_field(window, "pos_lambda_candidates", [0.04, 0.2])
    set_field(window, "can_id", 0x052)
    cfg = window.form.read(window.base_cfg)
    os.makedirs(OUTPUT_ROOT, exist_ok=True)
    path = os.path.join(OUTPUT_ROOT, "settings.json")
    save_settings(cfg, path)
    window.form.load(window.base_cfg)
    window.form.load(load_settings(window.base_cfg, path))
    again = window.form.read(window.base_cfg)
    window.close()
    print(f"  読み込み直した値: 上限 {again.range_max}、候補 {again.pos_lambda_candidates}、ID {again.can_id:#05x}")
    return again == cfg


TESTS = [
    ("画面から範囲を決めた調整を最後まで", test_full_run),
    ("Escで中止", test_cancel),
    ("設定の保存と読み込み", test_settings_file),
]


def main():
    """画面なしで、調整ツールの画面のテストを実行する(PySide6 がなければ省く)"""
    try:
        from PySide6.QtWidgets import QApplication
    except ImportError:
        print("SKIP: PySide6 がないので、画面のテストは省きます")
        return
    app = QApplication(sys.argv)
    failures = 0
    for name, func in TESTS:
        print("=====", name, "=====")
        if func(app):
            print("PASS", name)
        else:
            print("FAIL", name)
            failures += 1
    print("failures:", failures)
    sys.exit(failures)


if __name__ == "__main__":
    main()
