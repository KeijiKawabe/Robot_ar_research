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
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir "fastapi>=0.110" "uvicorn>=0.29" "websockets>=12" "anthropic>=2.20"

USER ${USERNAME}
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
