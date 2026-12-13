# Backend/server : FastAPI WebSocket サーバー + デバッグ用 WebUI

ロボット (ROS 2) と外 (ブラウザ、今後は Quest や LLM) をつなぐ窓口。
いまできること:
- 箱の一覧 (`/unity/scene/objects`) と置き場所 (`/scene/place_targets`) を WebSocket で配る
- 「この箱を取れ (この置き場所に置け)」という指令を `/pick/request` に出す
- ブラウザのデバッグ画面 (上から見た図。箱をクリックすると Pick 指令)
- 発話テキスト (`utterance`) を LLM (Claude) で解釈し、「どの箱を・どこへ」を決めて Pick & Place 指令にする。
  あいまいなときは動かさずに聞き返す (下の「LLM」)

## まだ無いもの
- 音声認識 (Quest 側でテキストにして `utterance` で送る想定)
- Pick & Place を実行するのは `Backend/ros2/scripts/pick_place.py` (`make sim` で起動)。
  動いていないときは画面に「Pick ノード: なし」と出て、指令は `no_executor` になる。

## 起動

### ROS と一緒に (Docker)
```bash
cd Backend/ros2
make build     # 初回と Dockerfile 変更後。fastapi を入れる層が最後に足されただけなので短時間で終わる
make sim       # MoveIt + RViz + Unity 連携 + このサーバー (:8000)
```
ブラウザで http://localhost:8000 を開く。`SERVER=false make sim` でサーバーなし。

### ROS なしで画面だけ確かめる (Windows でも可)
```bash
cd Backend/server
pip install -r requirements.txt
python -m app --bridge mock      # ダミーの箱 3 つと置き場所 2 つ。Pick は数秒で成功したことになる
```

## LLM (発話 → 指令)
`app/llm.py`。発話と、いま見えている箱 (id, label, 位置, 大きさ)、置き場所 (id, label)、直前までの
やりとりを Claude に渡し、次のどれかを JSON で受け取る (構造化出力)。

| action | 意味 | サーバーの動き |
|---|---|---|
| `pick` | `object_id` の箱を取る。`place_id` があればそこへ置く | `/pick/request` を出す |
| `release` | 持っている箱をその場で離す | `/pick/request` に release を出す |
| `clarify` | あいまいなので聞き返す (`reply` が質問) | 何も動かさない。次の発話は質問への答えとして解釈される |
| `none` | 指令ではない / LLM のエラー (`reply` に理由) | 何も動かさない |

LLM が返した id は、その時点の箱と置き場所の一覧に無ければ実行せず `clarify` に落とす。
やりとりの履歴は WebSocket の接続ごとに直近 6 回分だけ持つ (切断で消える)。

API キーは環境変数で渡す。Docker (`make sim`) のときは `Backend/ros2/.env` に書く (git には入れない):
```
ANTHROPIC_API_KEY=sk-ant-...
```
`anthropic` パッケージが要るので、初回は `make build` (最後の層だけなので短い)。
キーか `anthropic` が無いときは、従来のキーワード一致で動く (画面の「解釈:」に出る)。

| 環境変数 | 既定 | |
|---|---|---|
| `LLM` | `auto` | `claude` / `keyword` / `auto` (キーがあれば claude) |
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
| `utterance_result` | `text`, `action` (`pick` `release` `clarify` `none`), `object_id`, `place_id`, `reply` (ユーザーに見せる文), `meta` (所要時間など)。全クライアントに配る |
| `error` | `message` |

HTTP: `GET /api/state`、`POST /api/pick` (`{"object_id": "...", "place_id": null}`)。

## ファイル
- `app/main.py` サーバー本体 (HTTP / WebSocket)
- `app/ros_bridge.py` ROS との橋渡し (`RosBridge`) とダミー (`MockBridge`)
- `app/llm.py` 発話 → 指令 (Claude。プロンプトもここ)
- `app/static/index.html` デバッグ画面 (ビルド不要の 1 ファイル)
