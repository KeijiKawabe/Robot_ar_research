# ROS 2 (Humble) + MoveIt 2 + xArm7 on Docker (WSL2)

## 前提
- Windows 11 + WSL2 (WSLg が有効: `ls /mnt/wslg` で中身が見えること)
- WSL 内で `docker` / `docker compose` が使えること
  - Docker Desktop の場合: Settings → Resources → WSL integration で使用中のディストロを ON

## Makefile (よく使う操作)
```bash
make build        # イメージをビルド (BUILD_JOBS=2 などで並列数を変更)
make moveit       # xArm7 + MoveIt + RViz を起動 (GPU=1 で GPU 描画)
make shell        # 開発用シェル (ポート 10000 公開)
make exec         # 起動中の開発用コンテナに別シェルで入る
make endpoint     # Unity 用 ROS-TCP-Endpoint を起動
make down         # 停止・削除
make help         # 一覧
```

## ビルド
```bash
cd Backend/ros2
docker compose build        # 初回は 20〜40 分程度
```
メモリ不足でビルドが落ちる場合は `docker-compose.yml` の `BUILD_JOBS` を 2 などに下げる。

## MoveIt + RViz で xArm7 を動かす (実機なし)
```bash
docker compose up moveit
```
RViz が Windows 側にウィンドウで開く。MotionPlanning パネルでゴール姿勢を動かして
**Plan & Execute** を押すとアームが動く。

### RViz が重い / 表示がおかしい場合
GPU (D3D12) を使う:
```bash
docker compose -f docker-compose.yml -f docker-compose.gpu.yml up moveit
```
それでも描画が壊れる場合は、ソフトウェア描画に切り替える:
```bash
docker compose run --rm -e LIBGL_ALWAYS_SOFTWARE=1 moveit
```

## 開発用シェル
```bash
docker compose run --rm --service-ports ros2
# コンテナ内
ros2 launch xarm_moveit_config xarm7_moveit_fake.launch.py
```

## Unity 連携 (今後)
イメージには [ROS-TCP-Endpoint](https://github.com/Unity-Technologies/ROS-TCP-Endpoint) (main-ros2) をビルド済み。
`ros2` サービスはポート 10000 を公開しているので、コンテナ内で
```bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0
```
を実行し、Unity 側 (ROS-TCP-Connector) の接続先を `127.0.0.1:10000` にする。
