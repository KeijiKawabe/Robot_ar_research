#!/bin/bash
# xArm7 (グリッパー付き) の MoveIt + RViz (擬似コントローラ) と、Unity 用の
# ROS-TCP-Endpoint (:10000)、/unity/joint_states の中継、箱の Planning Scene 反映をまとめて起動する。
# RViz の MotionPlanning で Plan & Execute すると、Unity の xArm7 も同じ姿勢になる。
#
# 環境変数:
#   ADD_GRIPPER  (既定 true)   グリッパーを付けるか
#   JOINT_RATE   (既定 30)     Unity に送る関節角の周波数 [Hz]
#   SERVER       (既定 true)   デバッグ用 Web サーバー (Backend/server, :8000) を起動するか
set -e
ADD_GRIPPER=${ADD_GRIPPER:-true}
JOINT_RATE=${JOINT_RATE:-30.0}
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; }
trap cleanup EXIT INT TERM

ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10000 &
pids+=($!)
python3 "${SCRIPT_DIR}/joint_state_relay.py" --ros-args -p rate:=${JOINT_RATE} &
pids+=($!)
# Unity の箱 (/unity/scene/objects) を MoveIt の Planning Scene に反映
python3 "${SCRIPT_DIR}/scene_sync.py" &
pids+=($!)
# Unity の置き場所 (/unity/scene/place_targets) を /scene/place_targets と RViz マーカーに
python3 "${SCRIPT_DIR}/place_targets.py" &
pids+=($!)
# Unity からのコマンド (/unity/go_home など) を MoveIt の動作に変換
python3 "${SCRIPT_DIR}/unity_command_bridge.py" &
pids+=($!)
# /pick/request を受けて MoveIt で Pick & Place する (進み具合は /pick/status)
python3 "${SCRIPT_DIR}/pick_place.py" &
pids+=($!)
# デバッグ用 Web サーバー (FastAPI + WebSocket)。http://localhost:8000
SERVER_DIR=${SERVER_DIR:-/home/ros/server}
if [ "${SERVER:-true}" = "true" ] && [ -d "${SERVER_DIR}/app" ]; then
  if python3 -c "import fastapi, uvicorn, websockets" 2>/dev/null; then
    (cd "${SERVER_DIR}" && PYTHONDONTWRITEBYTECODE=1 exec python3 -m app --bridge ros --port 8000) &
    pids+=($!)
  else
    echo "[sim_unity] fastapi が無いのでデバッグ用 Web サーバーは起動しない (make build で入る)" >&2
  fi
fi

ros2 launch xarm_moveit_config xarm7_moveit_fake.launch.py add_gripper:=${ADD_GRIPPER}
