import threading

CANCEL_EVENT = threading.Event()


class TuningCancelled(Exception):
    pass


class Progress:

    def __init__(self):
        """今の段階と、記録中のデータを、画面など別のスレッドから読めるように持つ"""
        self.lock = threading.Lock()
        self.stage = ""
        self.record = None
        self.addr = 0

    def set_stage(self, text: str):
        """今の段階の名前を変える"""
        with self.lock:
            self.stage = text

    def set_record(self, rec, addr: int):
        """記録中のデータと、記録しているアドレス(4:位置、5:速度)を変える"""
        with self.lock:
            self.record = rec
            self.addr = addr

    def snapshot(self):
        """今の段階・記録中のデータ・アドレスを返す"""
        with self.lock:
            return self.stage, self.record, self.addr


PROGRESS = Progress()


def check_cancel():
    """中止が求められていたら、例外で調整を抜ける(最後の停止は run_tuning が行う)"""
    if CANCEL_EVENT.is_set():
        raise TuningCancelled("中止ボタン(Esc)で止めました")


def request_cancel():
    """調整の中止を求める(別のスレッドから呼んでよい)"""
    CANCEL_EVENT.set()


def reset_progress():
    """新しく調整を始める前に、中止の要求と段階・記録を消す"""
    CANCEL_EVENT.clear()
    PROGRESS.set_stage("")
    PROGRESS.set_record(None, 0)
