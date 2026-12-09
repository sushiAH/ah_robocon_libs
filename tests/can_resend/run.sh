#!/bin/bash
# CANの送り直し(ah_python_can の start_resend)を、仮想CANで確かめる
set -e
cd "$(dirname "$0")"
python3 test_can_resend.py
