# ROS 2 (Humble) + MoveIt 2 + xArm7 on Docker (WSL2)

## 前提
- Windows 11 + WSL2 (WSLg が有効: `ls /mnt/wslg` で中身が見えること)
- WSL 内で `docker` / `docker compose` が使えること
  - Docker Desktop の場合: Settings → Resources → WSL integration で使用中のディストロを ON

## Web で操作先を選ぶ

`Backend/ros2` で `make mangar` を実行し、[操作先の選択](http://localhost:8000) を開く。
選ぶまでは MoveIt、Unity 連携、Pick は起動しない。

- **Simulation** は仮想アームを起動し、操作画面を開く。実機 IP を設定していても接続しない。
- **Real** は表示された IP と周囲の安全を確認してから実機に接続し、カメラ操作画面を開く。IP を変える場合は `make mangar ROBOT_IP=192.168.1.xxx`。
- Web、Unity、RViz、`make init-pose` の操作先は共通。切り替えるときは動作終了を確認してから Ctrl+C で止め、再度 `make mangar`。古いタブは再読み込みする。
- 両モードとも既定で RealSense + YOLO を使用。カメラなしなら `make mangar REALSENSE=0 CAMERA=false`。
- 操作用 Web は既定でこの PC のみ。認証がないため、別端末から使う場合は信頼できる閉域網に限り `WEB_BIND` にホストの LAN 側 IP を指定する。

## Makefile (よく使う操作)
```bash
make build        # イメージをビルド (BUILD_JOBS=2 などで並列数を変更)
make moveit       # xArm7 + MoveIt + RViz を起動 (GPU=1 で GPU 描画)
make mangar       # ブラウザで Simulation / Real を選択
make sim          # Simulation を直接起動
make real         # 実機の xArm7 につなぐ (ROBOT_IP 既定 192.168.1.212)
make mock         # Web UI だけをダミーの箱で起動 (ROS なし。カメラ確認ページ http://localhost:8000/camera も)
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

## MangAR で検出した箱を表示する

USB デバッグを許可した Quest を 1 台接続し、`make mangar` でモードを選択する。
`make mangar`、`make sim`、`make real` は起動中に Quest の TCP 10000 番を PC に転送し、USB 再接続時にも復旧する。
自動転送を使わない場合は `QUEST_ROS=0` を指定する。起動済みの環境では `make quest` で転送だけ設定できる。
WSL では Windows の `adb.exe` を優先する。パスを指定する場合は `ADB=/path/to/adb.exe make quest` を使う。

MangAR で READY の A を左トリガー、B を右トリガーで固定する。順序は自由。
両方が固定されると、`desk_objects.py` が配信する `/scene/objects`（`frame_id=desk`）の物体が机上に半透明で表示される。
X を 1 秒長押しして固定を解除するか、配信が 3 秒途切れると非表示になる。
表示されない場合は `docker exec ros2_xarm_mangar /entrypoint.sh ros2 topic info /scene/objects -v` で
`desk_objects` の配信と `sceneobjects_RosSubscriber` の購読を確認する。

## Unity 連携
イメージには [ROS-TCP-Endpoint](https://github.com/Unity-Technologies/ROS-TCP-Endpoint) (main-ros2) をビルド済み。
`ros2` サービスはポート 10000 を公開しているので、コンテナ内で
```bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0
```
を実行し、Unity 側 (ROS-TCP-Connector) の接続先を `127.0.0.1:10000` にする。

## RViz で動かした xArm7 を Unity に同期する (`make mangar`)
```bash
make mangar            # GPU 描画なら make mangar GPU=1
```
1 つのコンテナで次のものを起動する (`scripts/sim_unity.sh`):
- xArm7 (グリッパー付き) + MoveIt + RViz (擬似コントローラ)
- ROS-TCP-Endpoint (0.0.0.0:10000)
- `scripts/joint_state_relay.py`: `/joint_states` (150Hz) を 30Hz に間引いて `/unity/joint_states` に流す
- `scripts/unity_command_bridge.py`: `/unity/go_home` を受けて MoveIt で初期位置へ移動
- (`CAMERA=true` のとき) `scripts/aruco_boxes.py`: 実カメラの ArUco マーカーから箱の位置を出す (後述)
- `scripts/scene_sync.py`: Unity から届く箱 (`/unity/scene/objects`) を MoveIt の Planning Scene に衝突物体として入れる (id は `unity/<名前>`)

Unity 側:
1. Robotics > ROS Settings で Protocol = **ROS2**、ROS IP Address = `127.0.0.1`、Port = `10000`
2. シーンの `UF_ROBOT` (xarm7.urdf を取り込んだもの) に `XArmJointStateSubscriber` を付けて Play
3. RViz の MotionPlanning でゴールを動かして Plan & Execute すると、Unity の xArm7 も同じ姿勢になる

### Unity から初期位置に戻す (S キー)
`scripts/unity_command_bridge.py` (`make mangar` で自動起動) が `/unity/go_home` (std_msgs/Empty) を受けると、
MoveIt で xArm7 を SRDF の `home` (全関節 0) に動かしてグリッパーを開く。
Unity 側はシーン内の GameObject に `XArmHomeCommand` を付けて Play し、S キーを押す。

環境変数: `ADD_GRIPPER=false make mangar` でグリッパーなし、`JOINT_RATE=60 make mangar` で送信周波数を変更。

### 箱を MoveIt に入れる
Unity: 箱 (DetectedObject) に `PlanningSceneObject`、シーンに `PlanningSceneObjectsPublisher` (1 つ) を付ける。
箱の位置・向き・大きさを link_base 基準で 5Hz 送り、動いた箱だけ MoveIt に送り直す。消した箱は MoveIt からも消える。
RViz では Scene Geometry に `unity/<名前>` として表示される。

Unity なしで試す:
```bash
docker exec -it ros2_xarm_mangar /entrypoint.sh ros2 topic pub --once /unity/scene/objects std_msgs/String \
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
docker exec -it ros2_xarm_mangar /entrypoint.sh ros2 topic pub --once /unity/scene/place_targets std_msgs/String \
  "{data: '{\"targets\": [{\"id\": \"tray_left\", \"label\": \"left tray\", \"size\": [0.15,0.15,0.1], \"position\": [0.35,0.25,0.0]}]}'}"
```

## 実カメラで箱の位置を測る (`scripts/aruco_boxes.py`)
環境カメラの画像から、箱の上面に貼った ArUco マーカーを検出し、箱の中心の姿勢を Unity と同じ形で
`/unity/scene/objects` に出す。`scene_sync.py`、Pick & Place、Web サーバー、LLM はそのまま使える。
Unity 側の `PlanningSceneObjectsPublisher` は止めること (同じトピックに 2 か所から出すと箱が出たり消えたりする)。

```bash
CAMERA=true make mangar
CAMERA=true CAMERA_ARGS="-p image_topic:=/usb_cam/image_raw -p camera_info_topic:=/usb_cam/camera_info" make mangar
```

用意するもの:
1. **マーカー**: `python3 scripts/make_aruco_markers.py --ids 0 1 2 --size-mm 40 --out markers` で PNG を作り、
   実寸で印刷して箱の上面の中心に貼る。印刷後に黒い枠の一辺を測る
2. **箱の定義**: `scripts/config/aruco_boxes.yaml` にマーカー ID ごとの箱の id・大きさ・マーカーの大きさを書く
3. **画像**: カメラのノードが `sensor_msgs/Image` と `sensor_msgs/CameraInfo` (キャリブレーション済み) を出していること
   (既定 `/camera/image_raw`, `/camera/camera_info`)。カメラのノード自体はまだこのリポジトリに無い
4. **カメラの位置**: TF `link_base` <- カメラの光学座標系 (画像の `frame_id`)。カメラとロボットのキャリブレーションが
   できるまでは、手で測った値を `ros2 run tf2_ros static_transform_publisher ...` で出して試せる

動き:
- 箱は机に水平に置かれている前提で、向きは z 軸まわりだけにする (`-p upright:=false` で 6DoF のまま)
- 机の高さ `table_z` (既定 0.0 = link_base の高さ) からマーカーの高さが決まるので、位置は「カメラからマーカーへの直線」と
  その高さの水平面の交点で求める。マーカーが小さく写ると PnP の奥行きは cm 単位でずれるため。
  箱を積むなど机に直接置かない場合は `-p table_z:=nan`
- 3 回続けて見えたら一覧に出し、2 秒見えなければ消す。小さな揺れは平滑化し、3 cm 以上動いたらすぐ追従する
- **つかんでいる箱は更新しない**: `/pick/status` が進行中の箱と、ロボットに attach されている箱は、最後の位置のまま出し続ける
  (グリッパーで隠れても消えない)。離したあと、次に見えた位置へ更新する
- `ros2 run rqt_image_view rqt_image_view /aruco_boxes/debug_image` で検出結果を見られる (緑 = 追跡中、橙 = 更新停止中)

テスト (カメラも ROS も不要、合成画像): `python3 tests/test_aruco_boxes_core.py`

ブラウザで確かめる (ROS 不要、PC のカメラや画像ファイルで検出と位置を見る): `make mock` で http://localhost:8000/camera
(`Backend/server/README.md` の「カメラ確認ページ」)

## 実機の xArm7 につなぐ (Real)
`make mangar` で Real を選ぶか、`make real` で直接起動すると、
実機につなぐ (`xarm7_moveit_realmove.launch.py`)。RViz に実機の今の姿勢が出る。

```bash
make real                                   # ROBOT_IP 既定 192.168.1.212
make real ROBOT_IP=192.168.1.xxx VEL_SCALE=0.1
make real REALSENSE=1 CAMERA=color          # RealSense で赤・緑・青の箱も見つける (下の節)
```

- 起動しただけでは動かない。動くのは RViz の Plan & Execute、Unity の S キー (go_home)、Web/LLM からの Pick 指令のとき
- 実機では速さの既定が 0.2 (シミュレーションは 0.3)。`VEL_SCALE` で変える。**非常停止ボタンを手元に置いて使う**
- 最初は RViz で実機と同じ姿勢が出ているか確かめ、小さな動きの Plan & Execute から試す
- つながらないとき: WSL から `ping 192.168.1.212` が通るか、xArm Studio など他のソフトがつないでいないか、
  コントローラーのエラーが出ていないか (xArm Studio でクリアできる)

## GhostAR で確認してから箱を移動する

1. Unity の `Assets/Main/Scenes/MangAR.unity` を Quest に Build And Run する。USB で接続し、
   Quest の空間データとカメラのアクセスを許可する。RealSense と Quest で同じ机の QR A・B を使う。
2. 既存の MangAR を停止してから `Backend/ros2` で `make ghost CAMERA=color` を起動する。
   必要に応じて別ターミナルで `make quest` を実行する。GhostAR の ROS TCP ポートは PC のループバックに限定する。
3. [起動画面](http://localhost:8000) で承認後の実行先を選ぶ。まず Simulation で試す。
   Real を選ぶと実機に接続し、そのセッション内で毎回 Ghost 再生と承認を行う。Simulation から自動で Real に切り替わることはない。
4. Quest で A を左トリガー、B を右トリガーで固定する。[操作画面](http://localhost:8000/real) で
   検出した箱と置き場所を指定するか、Quest で「ねえロボット、赤い箱を青い箱の手前に置いて」と話す。
   箱だけを言うと置き場所を聞き返す。画面からの箱だけの指示、手動ジョグ、ホーム、開放は GhostAR の対象外で、専用ノードは受理しない。
5. 水色のアームと黄色の仮想箱を確認する。Y で再生、左スティック押し込みで承認前の取消。
   最後まで再生して A をいったん離し、1.5 秒長押しで承認する。B は音声入力、X は QR リセットのまま。
   承認後の取消や非常停止を行う操作ではない。

`ghost_pick.py` が MoveIt の plan_only で一連の軌道を作り、`/ghost/preview` に関節角と把持区間を送る。
Unity は計画 ID と意思表示だけを `/ghost/decision` に返す。軌道は ROS 側に保持し、再生時間の終了から
45 秒で失効する。箱の移動・観測途絶・開始姿勢のずれなどで失効したら再度指示を出す。
観測途絶は、新しい画像の結果が PC に 1.5 秒届かないことで判定する (RealSense の時刻は PC の時計とずれるため比べない)。
実機では下降前の指の開きと閉じる際の目標位置を確認し、配置後はカメラで箱中心の水平位置を確認する。実行失敗後は状態を確認し、
必要な復旧を行ってセッションを再起動する。GhostAR でも通常の Pick と同じ記録済みの高さと指の目標位置を使う。閉じ量の記録がなければ箱幅から算出する。

通常の `make mangar` と `make real` は従来の動作。GhostAR は Pick & Place の承認に限定され、
RViz、別の ROS ノード、教示・再生コマンドなどの直接操作は制御しない。部屋の EffectMesh は表示専用で、
人や未登録の障害物を検出する機能はない。実機では可動範囲と周囲を確認し、非常停止を使える状態にする。

### シナリオを切り替える

`make ghost CAMERA=color` を起動して Simulation か Real を選んだあと、別のターミナルの `Backend/ros2` で打つ。
Real では、承認すると実機が障害物をよけた軌道で動く。衝突する軌道は承認も実行もできない。
机はシナリオの有無によらず、いつも避けて計画する (`ghost_pick.py` の `DESK`)。

- `make scenario`: いまのシナリオと一覧
- `make scenario NAME=collision`: 衝突に切り替える
- `make scenario NAME=none`: シナリオなしに戻す

Quest のアプリは起動したままでよい。障害物が入れ替わり、残っている Ghost と漫符、それまでの会話も消える。
Ghost の表示中と実行中は切り替わらない (衝突の漫符を出して答えを待っている間は切り替えられる)。
切り替えた時刻は `recordings/scenario_log.csv` に残る。`SCENARIO=collision` を付けて起動すると、最初からそのシナリオになる。

シナリオは `scripts/config/scenarios/<名前>.yaml` に 1 つずつ書く。障害物はそのシナリオだけに出る。
`trigger` に新しい出来事を使うときは `ghost_pick.py` に判定を足し、新しい漫符は Prefab を足して Quest に再ビルドする。

### シナリオ: 障害物に衝突する

`scripts/config/scenarios/collision.yaml` に書いた仮想の障害物が、Quest に半透明で出る。

1. 「赤い箱を左の置き場所に置いて」と話す。最初の軌道は障害物を無視して計画し、当たるかを MoveIt で確かめる。
2. 当たる場合は Ghost がその瞬間で止まり、漫符 (`UserApp/Assets/Resources/Manpu/<pattern>.prefab`) が出る。この軌道は承認できない。
   当たらない場合は漫符を出さず、その軌道をそのまま承認できる。
3. 「ぶつかります。どちら側を通りますか？」に、手前・奥・左・右・上のどれかで答える。
4. 障害物の横 (上) に経由点を置いて計画し直す。A の長押しで承認すると、見せた軌道を実行する。
   届かない、またはまだ当たるときは、別の通り道を聞き返す。

漫符の見た目は、Unity で `Assets/Main/Scenes/ManpuDebug.unity` を再生すると PC だけで確かめられる。

## RealSense と色で箱を見つける (`scripts/color_boxes.py`)
RealSense (D435) のカラー画像から赤・緑・青の箱を色で見つけ、`/unity/scene/objects` に出す。
id は `box_red` / `box_green` / `box_blue` (Web サーバーのダミーの箱と同じ名前、label は 赤い箱 / 緑の箱 / 青い箱)。

### 1. RealSense を WSL に渡す (Windows 側、最初の 1 回)
管理者の PowerShell で:
```powershell
winget install usbipd
usbipd list                          # "Intel(R) RealSense(TM) Depth Camera 435" の BUSID を見る (例 2-3)
usbipd bind --busid 2-3
```
以後は WSL で `make mangar` または `make real` を起動すると、起動中は共有済みの
D435 (8086:0b07) を4秒ごとに探し、WSL に自動接続する。後から USB 3 ポートに挿してもよい。
起動中に抜き差しして BUSID が変わっても再検出する。起動コマンドを終了すると監視も終了し、
接続済みのカメラは切断しない。`AUTO_ATTACH=0` で自動接続だけを無効化できる。
D435 が複数台ある場合は自動選択しないため、Windows で `usbipd list` を確認し、
対象の BUSID で `usbipd attach --wsl --busid 2-3 --auto-attach` を実行する。

### 2. Eye-to-Hand キャリブレーションを使う (いちばん正確。いまの既定)
`scripts/config/hand_eye.yaml` があると、`color_boxes.py` はカメラの位置をこれで決める (基準マーカーや QR は使わない)。
Windows の `Robot_test/hand_to_eye_translation.py` の結果 (npz) から作る:
```bash
python3 scripts/hand_eye.py import /mnt/c/Users/kei24/Robot_test/hand_eye_translation_result.npz --marker-offset-mm X Y Z
python3 scripts/hand_eye.py show      # カメラの位置と向き
```
- このキャリブレーションの変換は「カメラで見た点 -> そこにマーカーを持っていくときの TCP (フランジ)」なので、
  **マーカーとフランジのずれ** `--marker-offset-mm` (TCP − マーカー、link_base の向き、グリッパー下向き) を引かないと、
  箱の位置がそのぶんずれる。マーカーをフランジの真下 (軸上) に付けていれば `0 0 (フランジからマーカーまでの距離)`
- 2026-12-13 の結果は、机の QR A・B の写り方から `-0.1 -111.8 -41.5` と逆算した
  (マーカーがフランジから +y 方向に約 11 cm、上に約 4 cm)。実測できたら直す
- 確かめ方: Real ページの映像に、ロボットの **TCP (黄色の丸) と flange (橙の丸)** をカメラの位置から計算して描いている。
  実物の指先とフランジに重なっていれば合っている。ずれていれば marker_offset かキャリブレーションを見直す
- カメラを動かしたら撮り直す。使わないときは `CAMERA_ARGS='-p extrinsics:=reference'`

### 2. 基準マーカーを机に置く (カメラの位置を求める)
カメラの位置 (`link_base` <- カメラ) は、机の決まった位置に平らに置いた ArUco マーカー (ID 49、DICT_4X4_50) から求める。
```bash
python3 scripts/make_aruco_markers.py --ids 49 --size-mm 80 --out markers   # 実寸で印刷して黒い枠の一辺を測る
```
既定の置き場所はマーカーの中心が link_base で (0.30, -0.25, 0.0) [m]、マーカーの右方向が +x。
違う場所に置いたら `CAMERA_ARGS` で渡す:
```bash
make real REALSENSE=1 CAMERA=color CAMERA_ARGS='-p reference_position:="[0.35, -0.30, 0.0]" -p reference_size:=0.08 -p reference_yaw_deg:=0.0'
```
一度見えればカメラの位置を覚えるので、あとで箱や腕で隠れてもよい (カメラを動かしたら見えるようにする)。
求めたカメラの位置は TF (`link_base` -> `camera_link`) でも出るので、RViz の TF 表示で確かめられる。
マーカーを使わず静的 TF で出す場合は `-p extrinsics:=tf`。

### 2'. 机の QR コード A・B を基準にする (おすすめ)

机に貼ってある QR コード (中身が `A` と `B`) の中心を実機の手先で指し、その位置を基準にする。
ArUco の基準マーカーは要らない。`config/desk_calib.yaml` があれば `color_boxes.py` は自動でこちらを使う。

```bash
pip install xarm-python-sdk                                   # 手元の python3 に (ROS は要らない)
python3 scripts/desk_calib.py read                            # いまの手先の位置 (読むだけ。ロボットは動かさない)
python3 scripts/desk_calib.py record A --tip-offset-mm 172    # 手先を QR A の中心 (の真上) に合わせて実行
python3 scripts/desk_calib.py record B --tip-offset-mm 172    # 同じく QR B
python3 scripts/desk_calib.py solve --table-z 0               # 机の高さ (台座の底面と同じなら 0)
```

- 手先は真下向きにする (浮かせていてもよい。x, y だけ使う)。`--tip-offset-mm` はフランジ面から先端までの長さ
- QR の黒い部分の一辺と向きは、A と B が両方写った画像から逆算する (A–B の距離が分かっているため)。
  コンテナからは `scripts/` に書けないので、ログに出た値を `desk_calib.yaml` の `qr:` に書いておくと、
  次からは片方しか写っていなくてもカメラの位置が決まる
- 一度決まれば、腕で QR が隠れても最後の値を使う (カメラは固定の前提)

### 箱の上空へ動かす (位置の確認)

<http://localhost:8000/real> の「見つけた箱」の **上空へ** を押すと、手先がその箱の真上 (上面から 10 cm) へ動く。つかまない。
カメラで求めた位置が合っているかを、つかむ前に確かめるためのもの (`/pick/request` に `{"action": "hover", "object_id": ...}`)。

### 3. 箱の定義
`scripts/config/color_boxes.yaml` に色ごとの箱の大きさ (実物を測る) と HSV の範囲を書く。
照明で色の見え方が変わるので、見つからないときは S と V の下限を下げる。
`ros2 run rqt_image_view rqt_image_view` で `/color_boxes/debug_image` (見つけた箱と、はじいた理由) と
`/color_boxes/debug_mask` (色の範囲に入った画素) を見ながら合わせる。

### YOLO で見つける (`CAMERA=yolo`)
```bash
make mangar REALSENSE=1 CAMERA=yolo
```
色だけの検出 (`CAMERA=color`) は、リボンや光沢で色の領域が切れる箱や、同じ色の別の物がある机では不安定になる。
`CAMERA=yolo` は YOLO-World (学習なしで「gift box」などの言葉から物を探せる YOLO) で箱の候補の枠を出し、
枠の中の色 (色相) で 赤 / 緑 / 青 を決め、机の面に写した大きさと形が箱に合うものだけ残す (`scripts/yolo_boxes_core.py`)。
- 学習済みモデルそのままなので、枠の自信 (conf) は低く、QR の紙や布にも枠が付く。色と大きさで捨てるので問題ない
  (Real ページの「はじいた領域」に理由が出る)
- CPU で 1 枚 0.3〜0.5 秒 (既定で毎秒 4 枚まで)。モデルはイメージに入っている (`/opt/mangar/models/yolov8s-worldv2.pt`)
- 探す言葉は `CAMERA_ARGS='-p yolo_prompts:="gift box,box,toy block"'`、枠の下限は `-p yolo_conf:=0.02`
- 箱の大きさと色の範囲は `scripts/config/color_boxes.yaml` (色は H の範囲だけ使う)
- もっと確実にしたいときは、この箱の写真で YOLO を学習し直す (未対応)

### QR コード
画像に写った QR コードを読み、映像 (紫の枠と中身) と Real ページに出す。全体が写っていて、ある程度大きくないと読めない。
QR コードは ArUco の代わりにカメラの位置の基準にできる。QR の**黒い部分の一辺**と、**中心の位置** (link_base から) を測って渡す:
```bash
make mangar REALSENSE=1 CAMERA=yolo CAMERA_ARGS='-p reference_type:=qr -p reference_qr_text:=A -p reference_size:=0.10 -p reference_position:="[0.25, 0.0, 0.0]" -p reference_yaw_deg:=0.0'
```
`reference_yaw_deg` は QR を正しい向き (3 つの四角が左上・右上・左下) で見たときの右方向。link_base の +x と同じなら 0、+y なら 90。

### 位置の求め方
箱は机 (高さ `table_z`、既定 0.0) に水平に置かれている前提。色の領域の輪郭を「カメラからの直線」と「箱の上面の高さの水平面」の
交点に直し、側面のはみ出しまで含めた箱の輪郭が重なるように位置と向き (z 軸まわり) を合わせる。深度は使わない
(小さな箱の深度は揺れるため)。合成画像のテストで誤差 1 mm / 2° ほど。実際はカメラの位置の精度 (基準マーカー) で決まる。
追跡 (3 回見えたら出す、2 秒見えなければ消す、つかんでいる箱は更新しない) は `aruco_boxes.py` と同じ。

テスト (カメラも ROS も不要、合成画像): `python3 tests/test_color_boxes_core.py`、`python3 tests/test_yolo_boxes_core.py` (QR)

## デバッグ用 Web サーバー (`Backend/server`)
`make mangar` で FastAPI の WebSocket サーバーも起動する (初回は `make build` で fastapi を入れる)。
ブラウザで http://localhost:8000 を開くと、箱と置き場所が上から見た図で出る。箱をクリックすると
`/pick/request` に指令が出て、`scripts/pick_place.py` が Pick (置き場所を選んでいれば Place まで) を実行する。
詳しくは `Backend/server/README.md`。Web なしで直接起動する場合は `SERVER=false make sim` または `SERVER=false make real`。

## Pick & Place (`scripts/pick_place.py`)
`make mangar` で自動起動。`/pick/request` (JSON) を受けて MoveIt で xArm7 を動かし、進み具合を `/pick/status` に流す。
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
- 実機では `/xarm/get_gripper_position` で指の開きを確認する。下降前に箱幅より開いていることを確認する。閉じるときは目標位置の ±10 パルス以内で、0.1 秒間隔の 5 回の変動が 5 パルス以内になるまで最長 5 秒待つ。把持の成否や力は判定しない。空振りでも目標位置に達すると上昇する。
- Unity 側の箱は動かない (RViz の Planning Scene だけが動く)。Unity が箱の位置を 5 mm 以上変えて
  送ってくると、`scene_sync.py` が Unity の位置で上書きする
- 速さなどは `--ros-args -p velocity_scaling:=0.3 -p approach_height:=0.10` のように変えられる
  (一覧は `pick_place.py` の先頭)

## 姿勢を記録して再生する (`scripts/teach_record.py`, `scripts/teach_play.py`)
腕を動かして「よい姿勢」になったらスペースで保存し、あとでその順に再生する (ティーチング・プレイバック)。
関節角 7 つ・エンドエフェクタ (`link_base` から見た `link_tcp`)・グリッパー (`drive_joint`) を 1 点ずつ記録する。
Unity も WebUI も使わない。記録は `Backend/ros2/recordings/<名前>.yaml` (手で編集してよい)。

```bash
make mangar                                  # 別のターミナルで起動しておく (docker-compose.yml を変えたので一度 make down)
make teach NAME=pick_small_box            # 記録。既存に足すなら ARGS=--append、作り直すなら ARGS=--overwrite
make play  NAME=pick_small_box            # 再生
make play  NAME=pick_small_box ARGS="--steps 2-4 --vel 0.3"   # 一部だけ / ゆっくり / --dry-run で一覧だけ
```

記録のキー: `Space` 保存 / `o` `c` グリッパー開閉 / `[` `]` 少し開く・閉じる / `n` 名前を付ける /
`w` 待ち時間を付ける / `u` 1 つ消す / `p` 一覧 / `q` 終了。腕は RViz の MotionPlanning で動かす。

小さい箱をつかむ例: 箱の上 (開いた状態) → `Space` → 下ろす → `Space` → `c` (や `]`) で閉じる → `Space` → 持ち上げる → `Space`。
「下ろす」と「閉じる」を別の点にしておくと、再生時も下りきってから閉じる (腕 → グリッパーの順に動かすため)。

再生の動き:
- 最初の点へは MoveIt の経路計画で行く (障害物を避ける)。2 点目以降は記録した関節角の間を滑らかに補間して
  `/execute_trajectory` でそのまま流す。**衝突判定はしない** (教示した通りに動く。間に障害物を置かないこと)
- Ctrl-C で止まる
- 他のスクリプトからは `from teach_play import Player` で使える (`teach_play.py` の先頭)

制限:
- 記録した関節角をそのまま再生するので、箱が別の場所にあると届かない (箱の位置に合わせてずらす機能はまだ無い)
- 再生中に Planning Scene の箱は attach しない (RViz 上は箱が机に残る)

テスト (ROS 不要): `python3 tests/test_teach_core.py` (`make test` で全部)
