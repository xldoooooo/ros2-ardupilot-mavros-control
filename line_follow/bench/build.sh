#!/usr/bin/env bash
# This executable deliberately links no ROS or flight libraries.
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
mkdir -p "${1:?pass a private build directory}"
c++ -O3 -DNDEBUG -std=c++17 -Wall -Wextra -pthread -I/usr/include/eigen3 \
    -I"$root/src/onboard_control/include" "$root/line_follow/bench/consumer.cpp" \
    "$root/src/onboard_control/src/line_worker.cpp" "$root/src/onboard_control/src/line_reference.cpp" \
    "$root/src/onboard_control/src/line_task_frame.cpp" \
    -o "$1/consumer"
