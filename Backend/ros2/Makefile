# ROS 2 (Humble) + MoveIt 2 + xArm7 Docker 操作まとめ
#   GPU 描画を使う場合:  make moveit GPU=1
SHELL := /bin/bash

COMPOSE := docker compose -f docker-compose.yml
CLAUDE_BIN ?= $(realpath $(HOME)/.local/bin/claude)
ifneq ($(CLAUDE_BIN),)
export CLAUDE_BIN
COMPOSE += -f docker-compose.claude.yml
endif
ifeq ($(GPU),1)
COMPOSE += -f docker-compose.gpu.yml
endif
# 既定で RealSense を起動し、YOLO で箱を見つける。使わないときは REALSENSE=0 CAMERA=false
REALSENSE ?= 1
CAMERA ?= yolo
export REALSENSE CAMERA
# GhostAR の起動時のシナリオ。起動後は make scenario NAME=... で切り替える
SCENARIO ?=
export SCENARIO
ifeq ($(REALSENSE),1)
COMPOSE += -f docker-compose.realsense.yml
endif

BUILD_JOBS ?= 4
DEV_CONTAINER := ros2_xarm
MANGAR_CONTAINER := ros2_xarm_mangar
NAME ?= pick_small_box
ROBOT_IP ?= 192.168.1.212


.DEFAULT_GOAL := help
.PHONY: quest recover gripper-open grasp-save initial-save init-pose home help build rebuild moveit mangar sim real mock shell exec endpoint down logs ps clean

help: ## コマンド一覧を表示
	@grep -E '^[a-zA-Z_-]+:.*?## ' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-10s\033[0m %s\n", $$1, $$2}'
	@echo ""
	@echo "  オプション: GPU=1 (WSL GPU 描画), BUILD_JOBS=N (並列ビルド数, 既定 4)"
	@echo "             REALSENSE=0 (RealSense を使わない。既定 1), CAMERA=yolo|color|aruco|false (箱の見つけ方。既定 yolo)"
	@echo "             ROBOT_IP=... (Real の接続先), VEL_SCALE=0.2 (動く速さ)"

build: ## イメージをビルド
	$(COMPOSE) build --build-arg BUILD_JOBS=$(BUILD_JOBS)

rebuild: ## キャッシュなしでイメージを再ビルド
	$(COMPOSE) build --no-cache --build-arg BUILD_JOBS=$(BUILD_JOBS)

moveit: ## xArm7 + MoveIt + RViz (擬似コントローラ) を起動
	$(COMPOSE) up moveit

.PHONY: scenario
# NAME は WSL が PC 名を入れていることがあるので、コマンドに書いたときだけ使う
scenario: ## make ghost 中にシナリオを切り替える  NAME=collision|none (なしなら一覧)
	@docker exec $(MANGAR_CONTAINER) /entrypoint.sh python3 /home/ros/scripts/scenario_select.py "$(if $(filter command,$(origin NAME)),$(NAME))"

.PHONY: ghost
ghost: ## GhostAR で軌道を確認してから Quest で承認 (Simulation / Real)
	GHOST_PREVIEW=true ROS_TCP_BIND=127.0.0.1 $(MAKE) mangar

mangar: ## Web で Simulation / Real を選択して起動 (http://localhost:8000)
	REAL_ROBOT_IP="$(ROBOT_IP)" ROBOT_IP= SELECT_MODE=true bash scripts/with_realsense.sh bash scripts/with_speech.sh $(COMPOSE) up mangar

sim: ## Simulation を直接起動
	ROBOT_IP= SELECT_MODE=false bash scripts/with_realsense.sh bash scripts/with_speech.sh $(COMPOSE) up mangar

real: ## Real を直接起動 (実機の xArm7 に接続)
	@test -n "$(ROBOT_IP)" || { echo "ROBOT_IP が空です"; exit 1; }
	ROBOT_IP="$(ROBOT_IP)" SELECT_MODE=false bash scripts/with_realsense.sh bash scripts/with_speech.sh $(COMPOSE) up mangar

mock: ## Web UI だけをダミーの箱で起動 (:8000、ROS なし)。UI やカメラ確認ページ /camera のお試し用。mangar と同時には使えない
	$(COMPOSE) up mock

shell: ## 開発用コンテナを起動してシェルに入る (ポート 10000 公開)
	$(COMPOSE) run --rm --service-ports --name $(DEV_CONTAINER) ros2

exec: ## 起動中の開発用コンテナに別シェルで入る
	docker exec -it $(DEV_CONTAINER) /entrypoint.sh bash

quest: ## USB 接続の Quest から PC の ROS へ再接続
	bash scripts/quest_ros.sh

endpoint: ## Unity 用 ROS-TCP-Endpoint を起動 (0.0.0.0:10000)
	$(COMPOSE) run --rm --service-ports --name $(DEV_CONTAINER) ros2 \
		ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10000

teach: ## make mangar 中に姿勢を記録 (スペースで保存)  NAME=記録名 ARGS="--append"
	docker exec -it $(MANGAR_CONTAINER) /entrypoint.sh python3 /home/ros/scripts/teach_record.py $(NAME) $(ARGS)

play: ## make mangar 中に記録を再生  NAME=記録名 ARGS="--steps 2-4 --vel 0.3"
	docker exec -it $(MANGAR_CONTAINER) /entrypoint.sh python3 /home/ros/scripts/teach_play.py $(NAME) $(ARGS)

initial-save: ## make mangar 中に、いまの姿勢を InitialPose として記録 (recordings/initial_pose.yaml)
	docker exec -it $(MANGAR_CONTAINER) /entrypoint.sh bash -c "cd /home/ros/scripts && python3 save_initial_pose.py"

gripper-open: ## make mangar / make real 中に、グリッパーを開く (箱を持っていればその場で離す)
	docker exec $(MANGAR_CONTAINER) /entrypoint.sh ros2 topic pub --once -w 1 /pick/request std_msgs/msg/String '{data: "{\"action\": \"release\", \"request_id\": \"make-open\", \"source\": \"make\"}"}'

grasp-save: ## make mangar / make real 中に、いまの手先の高さとグリッパーを「箱をつかむ位置」として記録 (recordings/grasp_pose.yaml)。ARGS="--no-gripper" で高さだけ
	docker exec -it $(MANGAR_CONTAINER) /entrypoint.sh bash -c "cd /home/ros/scripts && python3 save_grasp.py $(ARGS)"

init-pose: ## 選択中のアームだけを MoveIt で InitialPose へ戻す
	docker exec $(MANGAR_CONTAINER) /entrypoint.sh ros2 topic pub --once -w 1 /unity/go_home std_msgs/msg/Empty "{}"

home: init-pose ## init-pose と同じ

test: ## ROS 不要のテストを手元の python3 で実行
	python3 tests/test_teach_core.py
	python3 tests/test_aruco_boxes_core.py
	python3 tests/test_color_boxes_core.py
	python3 tests/test_yolo_boxes_core.py
	python3 tests/test_desk_qr_core.py
	python3 tests/test_scenario.py

recover: ## 実機が停止状態 (非常停止・エラーのあと) から復帰させる: エラー消去 → サーボ ON → 軌道追従モード → コントローラー再開。アームは動かない
	docker exec $(MANGAR_CONTAINER) /entrypoint.sh bash -c '\
	  timeout 15 ros2 service call /xarm/clean_error xarm_msgs/srv/Call "{}"; \
	  timeout 15 ros2 service call /xarm/motion_enable xarm_msgs/srv/SetInt16ById "{id: 8, data: 1}"; \
	  timeout 15 ros2 service call /xarm/set_mode xarm_msgs/srv/SetInt16 "{data: 1}"; \
	  timeout 15 ros2 service call /xarm/set_state xarm_msgs/srv/SetInt16 "{data: 0}"; \
	  sleep 1; \
	  ros2 control set_controller_state xarm7_traj_controller active; \
	  ros2 control list_controllers'

down: ## コンテナを停止・削除
	$(COMPOSE) down --remove-orphans

logs: ## moveit サービスのログを表示
	$(COMPOSE) logs -f moveit

ps: ## コンテナの状態を表示
	$(COMPOSE) ps -a

clean: down ## コンテナとイメージを削除
	docker image rm -f robot-ar/ros2-xarm:humble
