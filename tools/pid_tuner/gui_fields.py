import dataclasses
import json

from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QLineEdit, QVBoxLayout,
                               QWidget)

from pid_tuner import TunerConfig

BIG = 1000000.0

GROUPS = ["接続とモーター", "範囲(アームなど動ける範囲が限られた機構)", "同定(開ループの試験)", "ゲインの計算",
          "自動調整と確認", "通信と保存"]

FIELDS = [
    ("can_interface", 0, "CANのインターフェース", "text", None, None, 0,
     "python-can のインターフェース名。Linuxなら socketcan"),
    ("can_channel", 0, "チャンネル", "text", None, None, 0, "例:can0"),
    ("can_id", 0, "モーターのCAN ID", "hex", None, None, 0, "ESP32_ID + モーター番号(例:0x050)"),
    ("motor_type", 0, "モーターの種類", "choice", ["dc", "m3508", "m2006"], None, 0,
     "dc:DCモーター版、m3508・m2006:DJI版"),
    ("position_sensor", 0, "位置センサー", "choice", ["encoder", "potentio"], None, 0,
     "potentio はDC版でポテンショ位置制御をするとき(常に範囲を決めて調整する)"),
    ("use_range", 1, "範囲を決めて調整する", "bool", None, None, 0,
     "エンコーダー・DJIで、動ける範囲が限られた機構のとき。ポテンショは常に範囲を決める"),
    ("range_min", 1, "絶対に超えない下限 [deg]", "float", -BIG, BIG, 1,
     "ポテンショは読みの絶対値。エンコーダー・DJIは、ツールを起動した位置を0とした角度(下限で起動して0にする)"),
    ("range_max", 1, "絶対に超えない上限 [deg]", "float", -BIG, BIG, 1, "下限と同じ基準の値"),
    ("stop_margin", 1, "止まるまでの余裕 [deg]", "float", 0.0, BIG, 1,
     "ファームウェアの範囲制限は余裕の半分、試験は余裕だけ内側。止めてから進む量の2倍以上必要"),
    ("max_test_travel", 1, "1回の試験で動かす上限 [deg]", "float", 0.0, BIG, 1, "16以上"),
    ("wait_hand_move", 1, "最初に手で中央付近へ動かす", "bool", None, None, 0,
     "最初の停止のあと、モーターに力を入れない状態で、手で動かすのを待つ"),
    ("move_input", 1, "小さく動かすPWM(DC)", "float", 0.0, 1000.0, 1,
     "方向合わせと移動に使う。不感帯より少し上(ゆっくり動き出す値)"),
    ("move_vel", 1, "小さく動かす速度(DJI) [rps]", "float", 0.0, 100.0, 3, "方向合わせと移動に使う"),
    ("step_base", 2, "ステップ前の入力", "float", -BIG, BIG, 1, "DCはPWM(不感帯より上)、DJIは電流指令値(普通0)"),
    ("step_amplitude", 2, "ステップの大きさ", "float", -BIG, BIG, 1, "DC 250、M3508 1000、M2006 600 が目安"),
    ("base_seconds", 2, "ステップ前の時間 [s]", "float", 0.0, 100.0, 2, ""),
    ("step_seconds", 2, "ステップ後の時間 [s]", "float", 0.0, 100.0, 2, "短すぎると速度が落ち着かず、DCの位置ゲインが出ない"),
    ("max_safe_vel", 2, "打ち切る速度 [rps]", "float", 0.0, 1000.0, 2, "これを超えたら試験を打ち切る。機構が安全な速度にする"),
    ("tuning_rule", 3, "調整則", "choice", ["simc", "zn"], None, 0, "simc(穏やか、既定)か zn(速いが振動的)"),
    ("vel_lambda_min", 3, "速度ループのλ [s]", "float", 0.0, 10.0, 3, "自動調整しないときに使う閉ループの時定数"),
    ("pos_lambda_min", 3, "位置ループのλ [s]", "float", 0.0, 10.0, 3, "自動調整しないときに使う閉ループの時定数"),
    ("pos_use_integral", 3, "DC版の位置PIDにI項を入れる", "bool", None, None, 0, ""),
    ("use_feedforward", 3, "前送りを使う(DC版)", "bool", None, None, 0,
     "PIDゲインと前送りはセットで使う。詳しくは feedforward.md"),
    ("auto_refine", 4, "候補を実機で試して選ぶ", "bool", None, None, 0, "λの候補を試し、評価値が最小のものを選ぶ"),
    ("vel_lambda_candidates", 4, "速度ループのλの候補 [s]", "list", None, None, 0, "カンマ区切り(例:0.015, 0.03, 0.06)"),
    ("pos_lambda_candidates", 4, "位置ループのλの候補 [s]", "list", None, None, 0, "カンマ区切り。大きいほど穏やか"),
    ("overshoot_weight", 4, "評価値の行き過ぎの重み", "float", 0.0, 100.0, 3, "大きくすると行き過ぎを嫌う"),
    ("steady_weight", 4, "評価値の定常偏差の重み", "float", 0.0, 100.0, 3, "大きくすると最後の偏差を嫌う"),
    ("run_verify", 4, "確認の試験をする", "bool", None, None, 0, ""),
    ("verify_wait", 4, "閉ループの試験のステップ前 [s]", "float", 0.0, 100.0, 2, ""),
    ("verify_seconds", 4, "閉ループの試験のステップ後 [s]", "float", 0.0, 100.0, 2, ""),
    ("verify_vel", 4, "速度の試験の目標 [rps]", "float", -100.0, 100.0, 3, ""),
    ("verify_pos", 4, "位置の試験で動かす量 [deg]", "float", -BIG, BIG, 1, ""),
    ("verify_profile_vel", 4, "位置の試験のプロファイル速度 [deg/s]", "float", 0.0, BIG, 1, ""),
    ("verify_profile_accel", 4, "位置の試験のプロファイル加速度 [deg/s²]", "float", 0.0, BIG, 1, ""),
    ("apply_result", 4, "最後にゲインをモーターに送る", "bool", None, None, 0, ""),
    ("sample_period", 5, "読み出しの周期 [s]", "float", 0.0005, 1.0, 4, ""),
    ("read_timeout", 5, "返信を待つ時間 [s]", "float", 0.0005, 1.0, 4, ""),
    ("resend_period", 5, "指令を送り直す周期 [s]", "float", 0.001, 10.0, 3, ""),
    ("output_dir", 5, "結果の保存先", "text", None, None, 0, "summary.txt・CSV・グラフを保存するフォルダ"),
]

PRESETS = {
    "dc": {"step_base": 150.0, "step_amplitude": 250.0, "max_safe_vel": 3.0, "move_input": 150.0, "verify_vel": 1.0},
    "m3508": {"step_base": 0.0, "step_amplitude": 1000.0, "max_safe_vel": 3.0, "move_vel": 0.2, "verify_vel": 1.0},
    "m2006": {"step_base": 0.0, "step_amplitude": 600.0, "max_safe_vel": 3.0, "move_vel": 0.2, "verify_vel": 1.0},
}


def make_widget(kind: str, options, low, high, decimals: int):
    """設定の種類に合った入力部品を作る"""
    if kind == "bool":
        return QCheckBox()
    if kind == "choice":
        combo = QComboBox()
        combo.addItems(options)
        return combo
    if kind == "float":
        spin = QDoubleSpinBox()
        spin.setRange(low, high)
        spin.setDecimals(decimals)
        spin.setKeyboardTracking(False)
        return spin
    return QLineEdit()


def set_widget(widget, kind: str, value):
    """入力部品に値を表示する"""
    if kind == "bool":
        widget.setChecked(bool(value))
        return
    if kind == "choice":
        widget.setCurrentText(str(value))
        return
    if kind == "float":
        if value is None:
            value = 0.0
        widget.setValue(float(value))
        return
    if kind == "hex":
        widget.setText(f"0x{int(value):03X}")
        return
    if kind == "list":
        texts = []
        for item in value:
            texts.append(f"{item:g}")
        widget.setText(", ".join(texts))
        return
    widget.setText(str(value))


def parse_list(text: str, label: str):
    """カンマ区切りの数の並びを読む(読めなければ ValueError)"""
    values = []
    for part in text.split(","):
        part = part.strip()
        if part == "":
            continue
        values.append(float(part))
    if len(values) == 0:
        raise ValueError(label + " に1つ以上の値を入れてください")
    return values


def read_widget(widget, kind: str, label: str):
    """入力部品から値を読む(読めなければ ValueError)"""
    if kind == "bool":
        return widget.isChecked()
    if kind == "choice":
        return widget.currentText()
    if kind == "float":
        return widget.value()
    if kind == "hex":
        try:
            return int(widget.text(), 16)
        except ValueError:
            raise ValueError(label + " は 0x050 のような16進数にしてください")
    if kind == "list":
        return parse_list(widget.text(), label)
    return widget.text()


class SettingsForm(QWidget):

    def __init__(self):
        """設定の一覧(FIELDS)から、グループごとの入力欄を作る"""
        super().__init__()
        self.widgets = {}
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        forms = []
        for title in GROUPS:
            group = QGroupBox(title)
            forms.append(QFormLayout(group))
            layout.addWidget(group)
        for name, group_index, label, kind, options, high, decimals, tip in FIELDS:
            low = options
            if kind != "float":
                low = None
            widget = make_widget(kind, options, low, high, decimals)
            widget.setToolTip(tip)
            forms[group_index].addRow(label, widget)
            self.widgets[name] = (widget, kind, label)
        layout.addStretch()

    def load(self, cfg: TunerConfig):
        """設定を入力欄に表示する"""
        for name in self.widgets:
            widget, kind, _ = self.widgets[name]
            set_widget(widget, kind, getattr(cfg, name))

    def apply_preset(self, motor_type: str):
        """モーターの種類ごとの目安の値を入力欄に入れる"""
        preset = PRESETS[motor_type]
        for name in preset:
            widget, kind, _ = self.widgets[name]
            set_widget(widget, kind, preset[name])

    def read(self, base: TunerConfig):
        """入力欄の値で設定を作る(読めない欄があれば ValueError)"""
        values = {}
        for name in self.widgets:
            widget, kind, label = self.widgets[name]
            values[name] = read_widget(widget, kind, label)
        return dataclasses.replace(base, **values)

    def motor_type(self):
        """選ばれているモーターの種類を返す"""
        return self.widgets["motor_type"][0].currentText()


def save_settings(cfg: TunerConfig, path: str):
    """設定をJSONファイルに保存する"""
    with open(path, "w", encoding="utf-8") as f:
        json.dump(dataclasses.asdict(cfg), f, ensure_ascii=False, indent=2)


def load_settings(base: TunerConfig, path: str):
    """JSONファイルの設定を読み、知らない項目は無視して設定を作る"""
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    values = {}
    for item in dataclasses.fields(base):
        if item.name in data:
            values[item.name] = data[item.name]
    return dataclasses.replace(base, **values)
