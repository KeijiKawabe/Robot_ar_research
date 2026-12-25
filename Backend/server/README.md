# Backend/server : FastAPI WebSocket サーバー + デバッグ用 WebUI

ロボット (ROS 2) と外 (ブラウザ、今後は Quest や LLM) をつなぐ窓口。
いまできること:
- 箱の一覧 (`/unity/scene/objects`) と置き場所 (`/scene/place_targets`) を WebSocket で配る
- 「この箱を取れ (この置き場所に置け)」という指令を `/pick/request` に出す
- ブラウザのデバッグ画面 (上から見た図。箱をクリックすると Pick 指令)
- 発話テキスト (`utterance`) を LLM (Claude) で解釈し、「どの箱を・どこへ」を決めて Pick & Place 指令にする。
  あいまいなときは動かさずに聞き返す (下の「LLM」)

## 操作先

`Backend/ros2` で `make mangar` を実行し、[起動画面](http://localhost:8000) で **Simulation** (仮想アーム) または **Real** (実機) を選ぶ。Real は接続先の確認が必要。選択は Unity・RViz と共通で、変更には停止と再起動が必要。カメラ操作画面はどちらでも使える。

外部クライアントは起動後に `GET /api/runtime` で `mode`、`robot_ip` と `run_id` を確認する。Real の操作には HTTP POST の `X-MangAR-Run` ヘッダー、WebSocket の `/ws?run=<run_id>` が必須。再起動時は操作先を確認し直す。これは古い画面からの誤送信防止用で、認証機能はない。

## ページ
- [音声テスト](http://localhost:8000/static/speech.html) で PC のマイクから日本語の文字起こしを試せる。
| URL | 何をするページか |
|---|---|
| `/` | **操作**。箱の一覧と上から見た図、Pick、置き場所、発話テスト |
| `/chat` | チャットで指示を送信し、聞き返しと実行状況を確認。箱と置き場所のボタンで ID を挿入 |
| `/real` | **カメラ操作**。RealSense の映像に検出結果 (箱の輪郭・名前・位置) を重ねて表示。「色の領域」に切り替えると HSV の範囲に入った画素が見える。画像が届いているか / カメラの位置が分かっているか / 箱がいくつ見えているか の確認と、どこに何があるかの上面図 |
| `/rviz` | **RViz (MoveIt の確認)**。MoveIt の Planning Scene に入っている箱を link_base (ロボットの原点) 基準で表示し、カメラが出した位置との差 [mm] を出す。手先 (link_tcp) の位置も出るので、RViz でグリッパーを箱の真上に動かして数値を比べられる |
| `/camera` | ArUco の確認 (ブラウザのカメラを使う。ROS なし。下の節) |

`/real` と `/rviz` は ROS につながっているとき (`make mangar`) だけ中身が出る。`/real` は検出ノードも要る:
```bash
cd Backend/ros2
make mangar REALSENSE=1 CAMERA=color
```
- 映像は `color_boxes.py` の `~/debug_image` を MJPEG にしたもの (`/api/real/stream.mjpg?view=debug|mask`)。ページを開いている間だけ読む
- 状態は `GET /api/real/state` (`/color_boxes/status` の中身と箱の一覧)、`GET /api/rviz/state` (`/get_planning_scene` の衝突物体と手先の TF)
- サーバー側は `app/monitor.py`

## カメラ確認ページ (`/camera`)
ROS もカメラのノードも無しで、ArUco マーカーの検出と箱の位置の計算を確かめる画面。http://localhost:8000/camera
ブラウザが PC のカメラ (または画像ファイル) のコマをこのサーバーに送り、`Backend/ros2/scripts/aruco_boxes_core.py`
(ROS ノード `aruco_boxes.py` と同じ計算) にかけた結果を、画像の上の枠・表・上から見た図で見せる。ROS には何も出さない。

```bash
cd Backend/server
pip install -r requirements.txt
python -m app --bridge mock          # http://localhost:8000/camera
```
Docker なら `cd Backend/ros2 && make mock` (このサーバーだけをダミーの箱で起動する。MoveIt も RViz も立てない)。
`make mangar` でも同じページを開けるが、ロボットが要らない確認にはこちらが軽い。

確かめる順番:
1. **テスト画像**を押す。サーバーが作った合成画像 (基準マーカー + 箱 3 つ) で、チェックがすべて ✓ になり、
   「正解との差」が数 mm なら、サーバー側 (OpenCV、箱の定義) は動いている
2. 「マーカーを印刷」で箱用 (ID 0, 1, 2 …、40 mm) と基準用 (ID 49、80 mm) の PNG を開き、実寸で印刷する
3. **カメラ開始**。マーカーをかざして緑や青の枠が付けば検出できている (距離はカメラから)
4. 基準マーカーを机の決まった位置に上向きに置き、設定に「中心の x, y, z」(link_base) と向きを入れる。
   上から見た図にカメラと箱が出る。箱を定規で測った位置に置いて、表の x, y と比べる
5. 「カメラの位置を固定」を入れると、基準マーカーを片付けたり隠れたりしても続けられる

注意:
- カメラの内部パラメータは、既定では水平画角 (65°) からの概算。画角が違うと距離がずれる。
  キャリブレーション済みなら「カメラの内部パラメータ」に fx, fy, cx, cy と画像の幅を入れる (歪みは補正しない)
- 箱の定義は `Backend/ros2/scripts/config/aruco_boxes.yaml` (環境変数 `ARUCO_CONFIG` で変更可)。書き換えたらページを読み込み直す
- ブラウザのカメラは `localhost` か https でしか使えない。別の PC から開くときは画像ファイルで試す
- つかんでいる箱の更新停止など ROS が要る部分はここでは確かめられない (`make mangar` の `CAMERA=true` と `/` の上面図で見る)

WebSocket は `/ws/camera` (バイナリ = JPEG 1 枚 → `result`)。詳しくは `app/camera_check.py` の先頭。

## 日本語音声認識の試験 (Quest 3 / Unity Editor)

WSL の NVIDIA GPU で faster-whisper を実行する。ROS や Claude の起動は不要。
音声はメモリ上で処理し、結果は画面と Unity ログに表示する。ブラウザの音声テストは文字にするだけで、
Quest / Unity Editor の `MangAR` は操作サーバーにも送る (「Quest の音声でロボットを動かす」)。

初回セットアップ (WSL、Python 3.11 で確認)

```bash
cd Backend/server
python3 -m venv ~/.venvs/robot-stt
~/.venvs/robot-stt/bin/python -m pip install -r requirements-speech.txt
```

### ブラウザで試す

セットアップ済みなら `Backend/ros2` で `make mangar` を実行すると WSL 上で認識サーバーも起動する。
既に起動しているサーバーは再利用する。自動起動を省くには `make mangar SPEECH=0`。
同じ PC の Chrome または Edge で [音声テスト](http://localhost:8000/static/speech.html) を開き、
「録音開始」でマイクを許可する。発話後に「録音停止」を押すと、認識結果、処理時間、録音の再生欄が表示される。
最長15秒で自動停止する。通信込みの時間は PCM 変換後の送信開始から結果受信まで。
録音中はタブを開いたままにする。ロボットや LLM に結果は送らない。

### 手動起動と Unity での確認

`make mock` などで音声認識のみ別途起動する場合 (リポジトリ直下)

```bash
bash Backend/server/speech.sh
```

手動起動後は [音声テスト単体](http://127.0.0.1:8001/static/speech.html) も利用できる。ROS や RViz は不要。

モデルは初回に自動取得する。ローカルの `~/.cache/robot-stt/turbo` に展開済みの場合はそちらを使う。
`WHISPER_MODEL=large-v3 bash Backend/server/speech.sh` で切替可能。終了は Ctrl+C。

- Editor では `MangAR` を再生する。
- Quest では開発者モードで USB 接続し、PC のデバッグを許可する。`make mangar` / `make ghost` の起動中は 10000・8000・8001 番の転送を自動で設定する。手動起動のときは `Backend/ros2` で `make quest` を実行するか、Windows の PowerShell で次を実行する (USB 再接続時も必要。操作サーバーも使うなら 8000 も同様)。

```powershell
& "C:\Program Files\Unity\Hub\Editor\6000.6.11f1\Editor\Data\PlaybackEngines\AndroidPlayer\SDK\platform-tools\adb.exe" reverse tcp:8001 tcp:8001
```

Quest では `MangAR` を Build And Run し、初回のマイク権限を許可する。

- 「ねえロボット、赤い箱を取って」と続けて話すと、約0.8秒の無音後に用件だけを表示する。
- 「ねえロボット」だけで区切ると「どうぞ、お話しください」と表示する。6秒以内に次の発話を開始する。
- 呼びかけを省く場合は、Editor の Game ビューで V キー、Quest で右手 B ボタンを押しながら話して離す。
- `CenterEyeAnchor` の `QuestSpeech` で `Wake Words` に呼びかけや表記違いを指定できる。小声を拾わない場合は `Voice Threshold` を下げ、環境音に反応する場合は上げる。

**マイクと送信範囲**　既定では待機中もマイクを使用する。音量がしきい値を超えた区間を前後の音声とともにPC上のWhisperに送り、戻った文字列の先頭で呼びかけを判定する。呼びかけ以外の会話や環境音もPCに送られる。`Use Wake Word` をオフにするとボタン操作時のみ録音する。呼びかけのあと、またはボタン操作での発話は操作サーバーにも送る。
録音上限は15秒。結果が出ないときは Windows で http://127.0.0.1:8001/docs が開くか確認する。
通信先はループバック限定で、Quest 単体での無線通信には対応していない。
`POST /transcribe` は `application/octet-stream` で PCM16 LE、モノラル、16 kHz、0.2〜15秒を受け取る。
返り値の `elapsed_ms` はサーバー内の認識時間で、録音や通信を含まない。

## Quest の音声でロボットを動かす

`Backend/ros2` で `make ghost CAMERA=color` を起動し、Quest の `MangAR` で話す。`RobotDialog.cs` が文字を
`/ws` に `{"type":"utterance","source":"quest","ack":true,"text":"..."}` として送り、`task_event` を字幕に出す。

1. 「ねえロボット、赤い箱を取って」→ 置き場所が無いので「赤い箱をどこに置きますか？」と聞き返す。
2. 10秒以内に「青い箱の手前」と答える (呼びかけは不要)。B を押しながら答えてもよい。
3. 「承知しました。…」のあと Ghost の動きが出る。最後まで見て A を 1.5 秒長押しで承認する。
4. 実行中、完了、失敗とその理由を字幕に出す。

`source` が `quest` のときは、箱を1つずつ運ぶ指示 (`pick` と `move`) だけを実行に進める。
Real では GhostAR (`make ghost`) 以外の起動だと運搬も受け付けない。聞き間違いをそのまま実機の動作にしないため。
GhostAR では、ブラウザの発話でも置き場所が無ければ聞き返す。

## ロボットとの連携
- Pick & Place を実行するのは `Backend/ros2/scripts/pick_place.py` (`make mangar` で起動)。
  動いていないときは画面に「Pick ノード: なし」と出て、指令は `no_executor` になる。

## 起動

### ROS と一緒に (Docker)
```bash
cd Backend/ros2
make build     # 初回と Dockerfile 変更後。fastapi を入れる層が最後に足されただけなので短時間で終わる
make mangar       # MoveIt + RViz + Unity 連携 + このサーバー (:8000)
```
ブラウザで http://localhost:8000 を開く。Web なしの直接起動には `SERVER=false make sim` または `SERVER=false make real` を使う。

### ROS なしで画面だけ確かめる (Windows でも可)
```bash
cd Backend/server
pip install -r requirements.txt
python -m app --bridge mock      # ダミーの箱 3 つと置き場所 2 つ。Pick は数秒で成功したことになる
```

## 横一列の整列

`Backend/server` で `LLM=keyword python3 -m app --bridge mock` を起動し、
[/chat](http://localhost:8000/chat) で「箱を全部横一列に並べて」を送信すると、
箱を現在の左右順で並べる。Claude では「赤と青を横一列に5cm間隔で並べて」のように
対象や間隔も指定できる。整列は1操作で、`object_ids` はロボットの左から右の順、
`spacing` は隣の箱との辺間距離 (m、既定 0.03、範囲 0.03〜0.15)。
他の操作ではそれぞれ空配列と null を返す。

- [arrangement.py](app/arrangement.py) が前後は箱の中心座標、左右は整列時の箱幅を含む範囲の中点に列を置く。
  link_base の x を揃え、y 降順に並べる。机面は z=0、箱の辺は座標軸に平行。
  既定の配置範囲は x=0.20〜0.60 m、y=−0.30〜0.30 m。実際の机やロボットの可動域を表す値ではない。
  実機では机の範囲、箱寸法、カメラの座標変換、把持に必要な空き幅を事前に確認する。
- 移動済みの位置を考慮し、配置先に他の箱が重ならない順序を事前計算する。
  仮置きが必要な入れ替えには未対応。経路と到達性は既存の MoveIt 処理が各移動時に確認する。
- 各箱で ROS の成功通知 (最大120秒) と新しい観測2回 (最大6秒) を待つ。
  中心の水平誤差6mm、向き5度以内 (180度の反転は同じ向き) を許容する。
  水平誤差3cm以内で許容差を超えたら1回だけ再配置する。失敗や観測切れでは以降の送信を止める。
  タイムアウトは送信済みの動作をキャンセルしない。
- 色検出では `scripts/config/color_boxes.yaml` の `fixed_yaw_deg: null` で向きを実測する。
  ArUco と色検出では `image_stamp` と `observed_ids` で古い画像と追跡中の保持値を除く。
  これらの情報がない Unity 等の配信元では、受信時刻と配信された姿勢を使う。
- 親の `task_event` は `arranging` (step, total, retry, child_request_id)、
  `verifying`、最後に `succeeded` または `failed`。各移動は個別の request_id で追跡できる。

## LLM (発話 → 指令)
`app/llm.py`。発話と、いま見えている箱 (id, label, 位置, 大きさ)、置き場所 (id, label)、直前までの
やりとりを Claude に渡し、次のどれかを JSON で受け取る (構造化出力)。

| action | 意味 | サーバーの動き |
|---|---|---|
| `pick` | `object_id` の箱を取る。`place_id` があればそこへ置く | `/pick/request` を出す |
| `release` | 持っている箱をその場で離す | `/pick/request` に release を出す |
| `arrange` | `object_ids` の箱を横一列に配置 | Python が各座標を計算し、1箱ずつ実行と再観測を行う |
| `clarify` | あいまいなので聞き返す (`reply` が質問) | 何も動かさない。次の発話は質問への答えとして解釈される |
| `none` | 指令ではない / LLM のエラー (`reply` に理由) | 何も動かさない |

LLM が返した id は、その時点の箱と置き場所の一覧に無ければ実行せず `clarify` に落とす。
やりとりの履歴は WebSocket の接続ごとに直近 6 回分だけ持つ (切断で消える)。

API キーは環境変数で渡す。Docker (`make mangar`) のときは `Backend/ros2/.env` に書く (git には入れない):
```
ANTHROPIC_API_KEY=sk-ant-...
```
`anthropic` パッケージが要るので、初回は `make build` (最後の層だけなので短い)。
個人利用で Claude Code を使う場合は、WSL の `~/.local/bin/claude` に CLI をインストールし、
`Backend/ros2/.env` に `CLAUDE_CODE_OAUTH_TOKEN` を設定する。`make mangar` などの起動時に
CLI 本体を読み取り専用でマウントする。別の場所にある場合は `CLAUDE_BIN` に実体の絶対パスを指定する。
操作ページに「解釈: claude-code (opus)」と表示される。発話、直近の履歴、箱・置き場所の情報が Claude に送られる。
CLI の通信や認証が失敗した場合、その発話ではロボットを動かさない。

| 環境変数 | 既定 | |
|---|---|---|
| `LLM` | `auto` | `auto` は `claude` (API キー)、`claude-code` (OAuth)、`keyword` の順に選択 |
| `CLAUDE_CODE_MODEL` | `opus` | Claude Code 用のモデル |
| `LLM_MODEL` | `claude-fable-5-2` | 速さ・料金を優先するなら `claude-sonnet-5-5` や `claude-haiku-5-5` |
| `LLM_EFFORT` | `low` | 考える深さ。低いほど速い |
| `LLM_TIMEOUT` | `30` | 秒 |
| `LLM_FALLBACK` | `1` | モデルが安全上の理由で断ったとき、API 側で別モデルに回す (ベータ機能)。`0` で使わない |
| `LLM_EXTRA_PROMPT` / `LLM_EXTRA_PROMPT_FILE` | | プロンプトに足す文。例:「ユーザーはロボットの正面に向かい合って立っている」 |

箱を「赤い箱」のように呼べるようにするには、Unity の箱 (`PlanningSceneObject`) の Label に呼び名を入れる
(`/unity/scene/objects` の `label` として届く)。無いと LLM は id と位置・大きさだけで判断する。
「左」「右」は、立ち位置を `LLM_EXTRA_PROMPT` で教えないと、解釈が分かれる場面では聞き返す。

ROS なしで試す:
```bash
pip install -r requirements.txt
set ANTHROPIC_API_KEY=sk-ant-...      # PowerShell は $env:ANTHROPIC_API_KEY="..."
python -m app --bridge mock           # 赤い箱 / 緑の箱 / 青い箱 と ゾーン A / B
```
画面の「発話テスト」に「赤い箱を A に置いて」「箱を取って」(→ 聞き返し) などを入れる。

## ROS との橋渡し
サーバーの中で rclpy を別スレッドで回し、トピックを直接読む/出す (`app/ros_bridge.py`)。
rosbridge を使わない理由: 追加のプロセスとポートが要らない、MoveIt と同じコンテナで動くので
通信設定が要らない、あとで MoveIt のサービスやアクションを型付きでそのまま呼べる。
その代わりサーバーは ROS の入ったコンテナの中で動かす必要がある (ROS なしのときは mock)。

| 向き | トピック (std_msgs/String の JSON) | 内容 |
|---|---|---|
| 購読 | `/unity/scene/objects` | `{"frame_id","objects":[{"id","label"(任意),"size","position","orientation"}]}` |
| 購読 | `/scene/place_targets` (transient_local) | `{"frame_id","targets":[{"id","label","size","position","orientation"}]}` |
| 配信 | `/pick/request` | `{"request_id","object_id","planning_scene_id","place_id","source"}` |
| 購読 | `/pick/status` | `{"request_id","object_id","state","message"}` |

- `planning_scene_id` は MoveIt の Planning Scene 上の id (`unity/<id>`)。`place_id` は置き場所なしなら `null`。
- `/pick/request` に `{"request_id", "action": "release"}` を出すと「持っている箱をその場で離す」。
- `state` は `accepted / planning / moving / grasping / lifting / placing / succeeded / failed` を想定
  (`succeeded` `failed` で終了扱い。途中の名前は自由)。

Pick ノードなし (`pick_place.py` を止めた状態) で口だけ確かめる:
```bash
ros2 topic echo /pick/request                       # 画面で箱をクリックすると流れる
ros2 topic pub --once /pick/status std_msgs/String \
  "{data: '{\"request_id\": \"<上で見えた id>\", \"object_id\": \"box1\", \"state\": \"succeeded\"}'}"
```

## WebSocket (`ws://<host>:8000/ws`)
すべて JSON で `type` を持つ。

クライアント → サーバー
| type | 中身 | 意味 |
|---|---|---|
| `pick` | `object_id`, `place_id` (任意), `source` (任意) | Pick (& Place) 指令 |
| `release` | | 持っている箱をその場で離す |
| `utterance` | `text` | 発話を解釈して指令にする (LLM の入口) |
| `get_state` / `get_info` / `ping` | | 状態の取り直し / Pick ノードの有無 / 疎通 |

サーバー → クライアント
| type | 中身 |
|---|---|
| `hello` | 接続直後の全状態 (`scene`, `place_targets`, `bridge`, `pick_executors`, `picks`) |
| `scene` | `frame_id`, `objects`, `stamp` (最大 10 Hz) |
| `place_targets` | `targets` (変わったときだけ) |
| `pick_status` | `request_id`, `object_id`, `state`, `message` (`sent` `no_executor` はサーバーが付ける) |
| `utterance_result` | `text`, `action` (`pick` `release` `arrange` `clarify` `none`), `object_id`, `place_id`, `reply` (ユーザーに見せる文), `meta` (所要時間など)。全クライアントに配る |
| `error` | `message` |

HTTP: `GET /api/state`、`POST /api/pick` (`{"object_id": "...", "place_id": null}`)。

## ファイル
- `app/main.py` サーバー本体 (HTTP / WebSocket)
- `app/ros_bridge.py` ROS との橋渡し (`RosBridge`) とダミー (`MockBridge`)
- `app/llm.py` 発話 → 指令 (Claude。プロンプトもここ)
- `app/static/index.html` デバッグ画面 (ビルド不要の 1 ファイル)
- `app/camera_check.py` / `app/static/camera.html` カメラ確認ページ (ArUco の検出と箱の位置)

## 発話パイプライン v1

既存の WebSocket の `utterance` を使う。発話ごとにサーバーが発行する `request_id` で
`utterance_result`、ROS の指令、`pick_status`、新しい `task_event` を追跡できる。
聞き返しへの回答は同じ接続で送る。次の発話には新しい ID が付く。

1. [task_protocol.py](app/task_protocol.py) の `build_context` が `schema_version`、
   `capabilities`、`coordinates`、`objects`、`place_targets`、`history`、`utterance` を JSON にまとめる。
   履歴は解釈結果で、実行の成否は含まない。
2. [llm.py](app/llm.py) が `OUTPUT_SCHEMA` に従って解釈する。v1 では1発話につき最大1操作。
   pick の置き場所は登録済み ID または別の箱を基準とした相対位置を使える。keyword は ID 照合用の簡易モードで、否定や複数操作の意味は判別できない。
3. `validate` が型・操作と理由の整合性・ID を検査する。[main.py](app/main.py) で最新の一覧と照合し、
   実行するのは確定した pick / release / arrange のみ。ID の一致だけでは実物の移動や到達可能性は判定できない。
4. 発話由来の操作について全クライアントに以下のイベントを配信する。時刻はサーバーの Unix 秒。

| stage | state | 意味 |
|---|---|---|
| interpretation | interpreting / resolved / needs_input / ignored / error | 解釈中、確定、聞き返し、対象外、解釈エラー |
| dispatch | sent / no_executor / rejected | 送信、受信ノードなし、送信前に拒否 |
| execution | accepted / planning / moving / grasping / lifting / placing / succeeded / failed など | ROS が報告した状態をそのまま転送 |

例として、赤い箱が2つある場合、次のイベントで候補だけに「？」を重ねられる。

```json
{
  "type": "task_event", "schema_version": 1, "request_id": "example", "timestamp": 1800000000,
  "stage": "interpretation", "state": "needs_input",
  "action": "clarify", "reason": "ambiguous_object",
  "object_id": null, "place_id": "A",
  "candidate_object_ids": ["red_1", "red_2"], "candidate_place_ids": [],
  "reply": "どちらの赤い箱ですか？"
}
```

Unity では stage と state、reason、対象 ID を使って表示を選ぶ。reply や message の文字列を解析しない。
実行時の reason は ROS が reason_code を返す場合だけ設定する。現状は null で、failed だけから
到達不能や衝突を推定しない。表示手法の比較は同じイベントを使って Unity 側で切り替えられる。

操作を増やす際は EXECUTABLE、Command と OUTPUT_SCHEMA、プロンプト、検証、実行分岐、テストを合わせて更新する。
複数操作には各ステップの完了・中断を管理する処理を追加してから max_actions を変更する。
互換性のない変更では VERSION を上げる。

テストは Backend/server で `python3 -m unittest discover -s tests -v` を実行する。実機・API キーは不要。


### 発話で箱の隣に置く

Claude 接続時は「赤い箱を青い箱の手前に置いて」のように指示できる。
操作ページの上面図で下が手前 (−x)、上が奥 (+x)、左が +y、右が −y。
距離省略時は箱の端を 3 cm 空ける。「10cm 手前」は中心間の距離を表し、
「5cm 空けて」は端の間隔を表す (指定可能な間隔は 3〜15 cm)。

LLM は pick に reference_id、direction、必要なら distance_m (中心間) または spacing (端の間隔)
を指定する。サーバーが直近の観測から箱の向きを考慮して配置座標を求める。
整列と同じ配置範囲 (x 0.20〜0.60 m、y ±0.30 m) に箱全体が収まり、基準箱と 3 cm 以上、
他の観測箱と 1 cm 以上離れる場合に限り送信する。実行前に確認画面は出ない。

### 箱を今の位置から移動する

Claude 接続時に「赤い色のボックスを少し下にずらしてください」と送ると、箱をつかんで机上で 3 cm 移した先に置く。「少し」「ちょっと」は 3 cm。移動量は 1〜30 cm で指定できる。量が決まらないときは聞き返す。

- チャットの映像基準の上下左右は、色検出・YOLO ノードが送るカメラ姿勢から机上の方向を計算する。カメラ姿勢が取得できないときは「上面図で右に 5 cm」のように指定する。
- 操作ページとモックの上下左右は上面図基準。「手前」「奥」はどちらの画面でも上面図の下と上。高さを変える操作は対象外。
- 「赤を青に少し近づけて」「赤を青から 5 cm 遠ざけて」は現在位置からの移動量。「赤を青と緑の間に置いて」は 2 箱の中心の中点。直前の対象が明確なら「もう少し奥に」と続けられる。

WebSocket の utterance に view を指定できる（camera または top、既定 top）。move はサーバーが最新の観測を検査し、置き先を計算して既存の Pick & Place 指令として送る。解釈中に観測した箱が動いた場合、配置範囲外、他の箱と 1 cm の間隔を確保できない場合は送信しない。モックでは最初の発話でデモ用の緑の箱の自動移動が止まる。
