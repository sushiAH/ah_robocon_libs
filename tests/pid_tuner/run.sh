#!/bin/bash
# PIDゲイン同定ツールを、ファームウェアの処理とモーターのモデルを使ってPC上でテストする
set -e
cd "$(dirname "$0")"
./build_sim.sh
python3 test_identify.py
python3 test_tuner_e2e.py
python3 test_range_e2e.py
python3 test_tuner_gui.py
