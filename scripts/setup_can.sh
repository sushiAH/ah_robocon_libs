#!/bin/bash
# can0を1Mbps、バスオフからの自動復帰つきで立ち上げる
set -e

CAN_IF=can0
BITRATE=1000000
RESTART_MS=100

sudo ip link set "$CAN_IF" down || true
sudo ip link set "$CAN_IF" type can bitrate "$BITRATE" restart-ms "$RESTART_MS"
sudo ip link set "$CAN_IF" up
ip -details link show "$CAN_IF"
