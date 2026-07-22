#!/bin/bash
# 初始化 USB 转 CAN 接口（Linker Hand O6 使用 1Mbps CAN）。
# 在启动 ros2_hand_ws 之前手动完成，避免官方节点尝试从 setting.yaml 读取 sudo 密码。
#
# 用法:  bash scripts/setup_can.sh [can接口名=can0] [比特率=1000000]
set -e
CAN_IF=${1:-can0}
BITRATE=${2:-1000000}

echo "[setup_can] 重置 ${CAN_IF} @ ${BITRATE}bps ..."
sudo ip link set "${CAN_IF}" down 2>/dev/null || true
sudo ip link set "${CAN_IF}" up type can bitrate "${BITRATE}"
echo "[setup_can] 当前状态:"
ip -details link show "${CAN_IF}"
echo "[setup_can] ✅ 完成。若失败请确认 USB-CAN 已插好、蓝灯常亮。"
