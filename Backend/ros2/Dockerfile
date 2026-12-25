# ROS 2 Humble + MoveIt 2 + xArm7 (xarm_ros2) + ROS-TCP-Endpoint (for Unity)
FROM osrf/ros:humble-desktop

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
ARG BUILD_JOBS=4

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    LANG=C.UTF-8

# 基本ツール + MoveIt 2
RUN apt-get update && apt-get install -y --no-install-recommends \
        git sudo python3-colcon-common-extensions python3-rosdep python3-vcstool \
        ros-humble-moveit ros-humble-moveit-servo \
        ros-humble-ros2-control ros-humble-ros2-controllers \
        mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# ホスト(WSL)のユーザーと UID/GID を合わせた一般ユーザー
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# ソース取得
ENV XARM_WS=/home/${USERNAME}/xarm_ws
WORKDIR ${XARM_WS}/src
RUN git clone --depth 1 -b humble --recursive --shallow-submodules \
        https://github.com/xArm-Developer/xarm_ros2.git \
    && git clone --depth 1 -b main-ros2 \
        https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git

# 依存解決
WORKDIR ${XARM_WS}
RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/*

# ビルド (メモリ不足になる場合は BUILD_JOBS を下げる)
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && MAKEFLAGS="-j${BUILD_JOBS}" colcon build \
        --parallel-workers ${BUILD_JOBS} \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && chown -R ${USER_UID}:${USER_GID} /home/${USERNAME}

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "source ${XARM_WS}/install/setup.bash" >> /home/${USERNAME}/.bashrc

# デバッグ用 Web サーバー (Backend/server) の依存。ビルド済みの層を壊さないよう最後に足す
# python3-opencv (aruco 入り) と python3-yaml は scripts/aruco_boxes.py 用 (ros-humble-desktop に入っているはずだが明示)
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-opencv python3-yaml \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir "fastapi>=0.110" "uvicorn>=0.29" "websockets>=12" "anthropic>=2.20"

# RealSense (scripts/sim_unity.sh の REALSENSE=true)。WSL では Windows 側で usbipd を使って USB を渡す
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-realsense2-camera \
    && rm -rf /var/lib/apt/lists/* \
    && usermod -aG video,plugdev ${USERNAME}

# YOLO (scripts/yolo_boxes_core.py、CAMERA=yolo) と QR コードの読み取り。
#  - apt の Python パッケージ (sympy など) と衝突しないよう、一般ユーザーの ~/.local に入れる
#  - torch は CPU 版 (GPU 版は数 GB 大きい)。ultralytics が新しい OpenCV (QR の中身を読める) と numpy 1.26 を入れる
#  - CLIP は YOLO-World に「探す物の言葉」を渡すのに要る
RUN mkdir -p /opt/mangar/models && chown ${USER_UID}:${USER_GID} /opt/mangar/models

USER ${USERNAME}
RUN python3 -m pip install --user --no-cache-dir --no-warn-script-location -U pip \
    && python3 -m pip install --user --no-cache-dir --no-warn-script-location \
        torch torchvision --index-url https://download.pytorch.org/whl/cpu \
    && python3 -m pip install --user --no-cache-dir --no-warn-script-location \
        ultralytics "numpy<2" ftfy regex "git+https://github.com/ultralytics/CLIP.git" \
    && python3 -c "import clip, cv2, ultralytics; print('opencv', cv2.__version__, 'ultralytics', ultralytics.__version__)"
# モデルをイメージに入れておく (起動のたびに取りに行かない)。set_classes で CLIP の重みも ~/.cache/clip に入る
RUN cd /opt/mangar/models \
    && python3 -c "from ultralytics import YOLOWorld; m = YOLOWorld('yolov8s-worldv2.pt'); m.set_classes(['box'])"

# xArm SDK 1.18.2 はグリッパーの返事を 1 バイト短く受け取り、位置が 256 の倍数に、エラー番号が 0 になる。
# 返事の先頭には host_id が付くので、その分を足す。上流で直っていれば何もしない。
RUN cd ${XARM_WS} && F=src/xarm_ros2/xarm_sdk/cxx/src/xarm/core/instruction/uxbus_cmd.cc \
    && if grep -q 'rx_data, 3 + count \* 2, UXBUS_CONF::ROBOT_RS485_HOST_ID' $F; then \
        sed -i 's/rx_data, 3 + count \* 2, UXBUS_CONF::ROBOT_RS485_HOST_ID/rx_data, 4 + count * 2, UXBUS_CONF::ROBOT_RS485_HOST_ID/' $F \
        && . /opt/ros/${ROS_DISTRO}/setup.sh \
        && MAKEFLAGS="-j${BUILD_JOBS}" colcon build --packages-select xarm_sdk --cmake-args -DCMAKE_BUILD_TYPE=Release; \
    else echo 'xArm SDK: グリッパーの読み取りの修正は不要'; fi
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
