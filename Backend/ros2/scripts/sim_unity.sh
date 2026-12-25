#!/bin/bash
# xArm7 (グリッパー付き) の MoveIt + RViz (擬似コントローラ、ROBOT_IP を渡すと実機) と、Unity 用の
# ROS-TCP-Endpoint (:10000)、/unity/joint_states の中継、箱の Planning Scene 反映をまとめて起動する。
# RViz の MotionPlanning で Plan & Execute すると、Unity の xArm7 も同じ姿勢になる。
#
# 環境変数:
#   ADD_GRIPPER  (既定 true)   グリッパーを付けるか
#   JOINT_RATE   (既定 30)     Unity に送る関節角の周波数 [Hz]
#   SERVER       (既定 true)   デバッグ用 Web サーバー (Backend/server, :8000) を起動するか
#   CAMERA       (既定 false)  実カメラで箱を見つけるか。true / aruco = ArUco マーカー (aruco_boxes.py)、
#                              color = 色 (color_boxes.py、赤・緑・青の箱)、
#                              yolo = YOLO で箱の枠を出して色で区別 (color_boxes.py -p detector:=yolo)。使うときは
#                              Unity 側の PlanningSceneObjectsPublisher を止める (同じトピックに出すため)
#   CAMERA_ARGS  aruco_boxes.py / color_boxes.py に渡す ROS 引数 (例: "-p table_z:=0.0")
#   REALSENSE    (既定 false)  RealSense を起動するか (カラー 1280x720 15fps。画像は /camera/camera/color/image_raw)
#   ROBOT_IP     (既定 空)     実機の xArm の IP。指定すると擬似コントローラではなく実機につなぐ (xarm7_moveit_realmove)
#   GO_INITIAL_ON_START (既定 シミュレーション true / 実機 false)  起動時に InitialPose (recordings/initial_pose.yaml) へ動くか
#   VEL_SCALE    (既定 実機 0.2 / シミュレーション 0.3)  Pick & Place と go_home の速さ (全速に対する比)
set -e
SERVER_DIR=${SERVER_DIR:-/home/ros/server}
if [[ ${SELECT_MODE:-false} == true && ${SERVER:-true} == true ]]; then
  unset SELECT_MODE ROBOT_IP
  cd "$SERVER_DIR"
  echo "操作先を選択してください http://localhost:8000"
  exec python3 -B -m app.launcher
fi
ADD_GRIPPER=${ADD_GRIPPER:-true}
CAMERA=${CAMERA:-false}
case "${REALSENSE:-false}" in 1|true|TRUE|yes) REALSENSE=true ;; *) REALSENSE=false ;; esac
if [ -n "${ROBOT_IP:-}" ]; then
  VEL_SCALE=${VEL_SCALE:-0.2}
  GO_INITIAL_ON_START=${GO_INITIAL_ON_START:-false}   # 実機は勝手に動かさない
  echo "[sim_unity] 実機 xArm (${ROBOT_IP}) につなぐ。速さ ${VEL_SCALE}。非常停止ボタンを手元に置くこと" >&2
else
  VEL_SCALE=${VEL_SCALE:-0.3}
  GO_INITIAL_ON_START=${GO_INITIAL_ON_START:-true}
fi
VEL_ARGS="-p velocity_scaling:=${VEL_SCALE} -p acceleration_scaling:=${VEL_SCALE}"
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
PICK_NODE=pick_place.py
if [[ ${GHOST_PREVIEW:-false} == true ]]; then
  PICK_NODE=ghost_pick.py
fi
if [[ $PICK_NODE == pick_place.py || -z ${ROBOT_IP:-} ]]; then
  python3 "${SCRIPT_DIR}/unity_command_bridge.py" --ros-args ${VEL_ARGS} -p go_initial_on_start:=${GO_INITIAL_ON_START} &
  pids+=($!)
fi
# カメラで見つけた箱を机の座標 (QR A・B 基準) に直して Unity へ (/scene/objects)。desk_calib.yaml が無ければ何もしない
python3 "${SCRIPT_DIR}/desk_objects.py" &
pids+=($!)
# /pick/request を受けて MoveIt で Pick & Place する (進み具合は /pick/status)
python3 "${SCRIPT_DIR}/${PICK_NODE}" --ros-args ${VEL_ARGS} &
pids+=($!)
# RealSense (カラーだけ。深度は使わないので切って USB の帯域を空ける)
CAM_TOPICS=""
if [ "${REALSENSE:-false}" = "true" ]; then
  ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=camera \
      enable_color:=true enable_depth:=false enable_infra1:=false enable_infra2:=false \
      rgb_camera.color_profile:=1280x720x15 &
  pids+=($!)
  CAM_TOPICS="-p image_topic:=/camera/camera/color/image_raw -p camera_info_topic:=/camera/camera/color/camera_info"
fi
# 実カメラ: 箱 -> /unity/scene/objects (Unity の箱の代わり)
case "${CAMERA}" in
  true|aruco)
    # shellcheck disable=SC2086
    python3 "${SCRIPT_DIR}/aruco_boxes.py" --ros-args ${CAM_TOPICS} ${CAMERA_ARGS:-} &
    pids+=($!) ;;
  color|yolo)
    # RealSense は自分で camera_link -> 光学座標系 の TF を出すので、こちらは link_base -> camera_link を出す
    if [ "${REALSENSE:-false}" = "true" ]; then CAM_TOPICS="${CAM_TOPICS} -p camera_root_frame:=camera_link"; fi
    if [ "${CAMERA}" = "yolo" ]; then CAM_TOPICS="${CAM_TOPICS} -p detector:=yolo"; fi
    # shellcheck disable=SC2086
    python3 "${SCRIPT_DIR}/color_boxes.py" --ros-args ${CAM_TOPICS} ${CAMERA_ARGS:-} &
    pids+=($!) ;;
  false|"") ;;
  *) echo "[sim_unity] CAMERA=${CAMERA} は分からない (true / aruco / color / yolo / false)" >&2 ;;
esac
# デバッグ用 Web サーバー (FastAPI + WebSocket)。http://localhost:8000
if [ "${SERVER:-true}" = "true" ] && [ -d "${SERVER_DIR}/app" ]; then
  if python3 -c "import fastapi, uvicorn, websockets" 2>/dev/null; then
    (cd "${SERVER_DIR}" && PYTHONDONTWRITEBYTECODE=1 exec python3 -m app --bridge ros --port 8000) &
    pids+=($!)
  else
    echo "[sim_unity] fastapi が無いのでデバッグ用 Web サーバーは起動しない (make build で入る)" >&2
  fi
fi

if [ -n "${ROBOT_IP:-}" ]; then
  ros2 launch xarm_moveit_config xarm7_moveit_realmove.launch.py robot_ip:=${ROBOT_IP} add_gripper:=${ADD_GRIPPER}
else
  ros2 launch xarm_moveit_config xarm7_moveit_fake.launch.py add_gripper:=${ADD_GRIPPER}
fi
