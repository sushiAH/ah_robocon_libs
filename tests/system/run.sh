#!/bin/bash
# 模擬ボード(ファームウェアの処理+モーターのモデル)を仮想CANにつなぎ、PC側のプログラムを通しで動かすシステムテスト
set -e
cd "$(dirname "$0")"
../pid_tuner/build_sim.sh
python3 test_system.py
