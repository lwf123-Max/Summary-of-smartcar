#!/bin/bash
# rk3588_npu.sh – 仅显示 RK3588 NPU 温度 / 频率 / 负载
# -------------------------------------------------------

# 颜色（可选）
GREEN='\033[0;32m'; YELLOW='\033[0;33m'; NC='\033[0m'

# 1) NPU 温度（thermal_zone6 为 RK3588 NPU）
echo -e "${GREEN}NPU 温度:${NC}"
awk '{printf "  %.1f °C\n", $1/1000}' /sys/class/thermal/thermal_zone6/temp

# 2) 当前频率
echo -e "${GREEN}NPU 当前频率:${NC}"
awk '{printf "  %d MHz\n", $1/1000000}' /sys/class/devfreq/fdab0000.npu/cur_freq

# 3) 支持频率列表
echo -e "${GREEN}NPU 支持频率列表:${NC}"
tr ' ' '\n' < /sys/class/devfreq/fdab0000.npu/available_frequencies | \
awk '{printf "  %d MHz\n", $1/1000000}'

# 4) 三核实时负载
echo -e "${GREEN}NPU 实时负载 (Core0 Core1 Core2):${NC}"
awk '/Core[0-2]/ {printf "  %s\n", $0}' /sys/kernel/debug/rknpu/load

echo