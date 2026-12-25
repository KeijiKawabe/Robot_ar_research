#!/usr/bin/env bash
# exec 後も同じ PID を監視し、compose が終了したら USB の再接続も終了する。
if [[ ${REALSENSE:-0} == 1 && ${AUTO_ATTACH:-1} == 1 && -n ${WSL_DISTRO_NAME:-} ]]; then
    python3 scripts/attach_realsense.py "$$" &
fi
if [[ ${QUEST_ROS:-1} == 1 ]]; then
    bash scripts/quest_ros.sh "$$" &
fi
exec "$@"
