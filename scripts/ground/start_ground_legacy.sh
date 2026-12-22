#!/usr/bin/env bash
# 旧版地面站沿用公共启动脚本的 ROS 设置、信号转发和退出清理。
exec bash "$(dirname "${BASH_SOURCE[0]}")/start_ground_all.sh" "$@" --ui legacy
