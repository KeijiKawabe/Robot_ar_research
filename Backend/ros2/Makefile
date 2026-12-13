# ROS 2 (Humble) + MoveIt 2 + xArm7 Docker 操作まとめ
#   GPU 描画を使う場合:  make moveit GPU=1
SHELL := /bin/bash

COMPOSE := docker compose -f docker-compose.yml
ifeq ($(GPU),1)
COMPOSE += -f docker-compose.gpu.yml
endif

BUILD_JOBS ?= 4
DEV_CONTAINER := ros2_xarm

.DEFAULT_GOAL := help
.PHONY: help build rebuild moveit sim shell exec endpoint down logs ps clean

help: ## コマンド一覧を表示
	@grep -E '^[a-zA-Z_-]+:.*?## ' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-10s\033[0m %s\n", $$1, $$2}'
	@echo ""
	@echo "  オプション: GPU=1 (WSL GPU 描画), BUILD_JOBS=N (並列ビルド数, 既定 4)"

build: ## イメージをビルド
	$(COMPOSE) build --build-arg BUILD_JOBS=$(BUILD_JOBS)

rebuild: ## キャッシュなしでイメージを再ビルド
	$(COMPOSE) build --no-cache --build-arg BUILD_JOBS=$(BUILD_JOBS)

moveit: ## xArm7 + MoveIt + RViz (擬似コントローラ) を起動
	$(COMPOSE) up moveit

sim: ## xArm7 + MoveIt + RViz + Unity 連携 (:10000) + デバッグ用 Web サーバー (:8000) をまとめて起動
	$(COMPOSE) up sim

shell: ## 開発用コンテナを起動してシェルに入る (ポート 10000 公開)
	$(COMPOSE) run --rm --service-ports --name $(DEV_CONTAINER) ros2

exec: ## 起動中の開発用コンテナに別シェルで入る
	docker exec -it $(DEV_CONTAINER) /entrypoint.sh bash

endpoint: ## Unity 用 ROS-TCP-Endpoint を起動 (0.0.0.0:10000)
	$(COMPOSE) run --rm --service-ports --name $(DEV_CONTAINER) ros2 \
		ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10000

down: ## コンテナを停止・削除
	$(COMPOSE) down --remove-orphans

logs: ## moveit サービスのログを表示
	$(COMPOSE) logs -f moveit

ps: ## コンテナの状態を表示
	$(COMPOSE) ps -a

clean: down ## コンテナとイメージを削除
	docker image rm -f robot-ar/ros2-xarm:humble
