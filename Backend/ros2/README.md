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

## RViz で動かした xArm7 を Unity に同期する (`make sim`)
```bash
make sim            # GPU 描画なら make sim GPU=1
```
1 つのコンテナで次の 5 つを起動する (`scripts/sim_unity.sh`):
- xArm7 (グリッパー付き) + MoveIt + RViz (擬似コントローラ)
- ROS-TCP-Endpoint (0.0.0.0:10000)
- `scripts/joint_state_relay.py`: `/joint_states` (150Hz) を 30Hz に間引いて `/unity/joint_states` に流す
- `scripts/unity_command_bridge.py`: `/unity/go_home` を受けて MoveIt で初期位置へ移動
- `scripts/scene_sync.py`: Unity から届く箱 (`/unity/scene/objects`) を MoveIt の Planning Scene に衝突物体として入れる (id は `unity/<名前>`)

Unity 側:
1. Robotics > ROS Settings で Protocol = **ROS2**、ROS IP Address = `127.0.0.1`、Port = `10000`
2. シーンの `UF_ROBOT` (xarm7.urdf を取り込んだもの) に `XArmJointStateSubscriber` を付けて Play
3. RViz の MotionPlanning でゴールを動かして Plan & Execute すると、Unity の xArm7 も同じ姿勢になる

### Unity から初期位置に戻す (S キー)
`scripts/unity_command_bridge.py` (`make sim` で自動起動) が `/unity/go_home` (std_msgs/Empty) を受けると、
MoveIt で xArm7 を SRDF の `home` (全関節 0) に動かしてグリッパーを開く。
Unity 側はシーン内の GameObject に `XArmHomeCommand` を付けて Play し、S キーを押す。

環境変数: `ADD_GRIPPER=false make sim` でグリッパーなし、`JOINT_RATE=60 make sim` で送信周波数を変更。

### 箱を MoveIt に入れる
Unity: 箱 (DetectedObject) に `PlanningSceneObject`、シーンに `PlanningSceneObjectsPublisher` (1 つ) を付ける。
箱の位置・向き・大きさを link_base 基準で 5Hz 送り、動いた箱だけ MoveIt に送り直す。消した箱は MoveIt からも消える。
RViz では Scene Geometry に `unity/<名前>` として表示される。

Unity なしで試す:
```bash
docker exec -it ros2_xarm_sim /entrypoint.sh ros2 topic pub --once /unity/scene/objects std_msgs/String \
  "{data: '{\"objects\": [{\"id\": \"box1\", \"size\": [0.05,0.05,0.05], \"position\": [0.4,0.0,0.025]}]}'}"
```

### 置き場所を指定する
Unity: 空の GameObject に `PlaceTarget` を付けて机の上に置く (位置 = 置いた箱の底面の中心、Y 回転 = 置く向き)。
Inspector で Target Id (指令で使う名前)、Label (LLM 用の呼び名)、Area Size (広さ) を設定。シーンに `PlaceTargetsPublisher` を 1 つ付ける。
ROS: `scripts/place_targets.py` が `/unity/scene/place_targets` を受け取り、
`/scene/place_targets` (String JSON, transient_local) に最新の一覧を出し、RViz に `/scene/place_targets/markers` (MarkerArray) で表示する。
置き場所は衝突物体ではないので Planning Scene には入れない。

Unity なしで試す:
```bash
docker exec -it ros2_xarm_sim /entrypoint.sh ros2 topic pub --once /unity/scene/place_targets std_msgs/String \
  "{data: '{\"targets\": [{\"id\": \"tray_left\", \"label\": \"left tray\", \"size\": [0.15,0.15,0.1], \"position\": [0.35,0.25,0.0]}]}'}"
```

## デバッグ用 Web サーバー (`Backend/server`)
`make sim` で FastAPI の WebSocket サーバーも起動する (初回は `make build` で fastapi を入れる)。
ブラウザで http://localhost:8000 を開くと、箱と置き場所が上から見た図で出る。箱をクリックすると
`/pick/request` に指令が出て、`scripts/pick_place.py` が Pick (置き場所を選んでいれば Place まで) を実行する。
詳しくは `Backend/server/README.md`。`SERVER=false make sim` でサーバーなし。

## Pick & Place (`scripts/pick_place.py`)
`make sim` で自動起動。`/pick/request` (JSON) を受けて MoveIt で xArm7 を動かし、進み具合を `/pick/status` に流す。
1. Planning Scene から箱 (`unity/<id>`) の位置とサイズを読む
2. グリッパーを開いて箱の真上へ移動し、まっすぐ下ろす (このときだけ箱とグリッパーの接触を許可)
3. 箱の幅まで閉じて、箱を `link_tcp` に attach して持ち上げる
4. `place_id` があれば `/scene/place_targets` の位置へ運び、下ろして開き、detach して home に戻る
   (`place_id` なしなら持ち上げたところで止まる。WebUI の「離す」でその場に置く)

Unity も WebUI も無しで試す:
```bash
make exec    # 別シェル
ros2 topic pub --once /unity/scene/objects std_msgs/String \
  "{data: '{\"objects\": [{\"id\": \"box1\", \"size\": [0.05,0.05,0.05], \"position\": [0.4,0.0,0.025]}]}'}"
ros2 topic pub --once /unity/scene/place_targets std_msgs/String \
  "{data: '{\"targets\": [{\"id\": \"tray_left\", \"size\": [0.15,0.15,0.1], \"position\": [0.35,0.25,0.0]}]}'}"
ros2 topic echo /pick/status &
ros2 topic pub --once /pick/request std_msgs/String \
  "{data: '{\"request_id\": \"t1\", \"object_id\": \"box1\", \"place_id\": \"tray_left\"}'}"
```

制限:
- 上からつかむだけ。箱は水平に置かれていて、横幅のどちらかが 8 cm 以下であること
- シミュレーション用。実機のグリッパーは別の指令が要る
- Unity 側の箱は動かない (RViz の Planning Scene だけが動く)。Unity が箱の位置を 5 mm 以上変えて
  送ってくると、`scene_sync.py` が Unity の位置で上書きする
- 速さなどは `--ros-args -p velocity_scaling:=0.3 -p approach_height:=0.10` のように変えられる
  (一覧は `pick_place.py` の先頭)
