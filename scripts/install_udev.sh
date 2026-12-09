#!/bin/bash
# U2D2のudevルール(low_latencyと /dev/dynamixel)を入れて反映する
set -e

RULE_FILE="$(dirname "$0")/99-dynamixel.rules"

sudo cp "$RULE_FILE" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "U2D2を挿し直すと /dev/dynamixel ができます"
