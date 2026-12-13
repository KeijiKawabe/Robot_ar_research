"""FastAPI の WebSocket サーバー。

  GET  /            デバッグ用 WebUI
  GET  /api/state   いまの状態 (箱の一覧など) を JSON で返す
  POST /api/pick    {"object_id": "box_red", "place_id": null} で Pick (& Place) 指令
  WS   /ws          双方向 (プロトコルは README.md)

起動:
  python3 -m app                 # rclpy があれば ROS、無ければ mock
  python3 -m app --bridge mock   # ROS なし (ダミーの箱)
"""
from __future__ import annotations

import asyncio
import json
import os
import time
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .llm import HISTORY_MAX_TURNS, make_interpreter
from .ros_bridge import (OBJECTS_TOPIC, PICK_REQUEST_TOPIC, PICK_STATUS_TOPIC,
                         PLACE_TARGETS_TOPIC, PLANNING_SCENE_PREFIX, make_bridge)

STATIC_DIR = Path(__file__).parent / 'static'
SCENE_PUSH_INTERVAL = 0.1   # 箱の一覧をクライアントに送る最短間隔 [s]
PICK_HISTORY_MAX = 50


class Hub:
    """接続中の WebSocket クライアントをまとめて扱う。"""

    def __init__(self):
        self.clients: set[WebSocket] = set()

    async def broadcast(self, message: dict):
        text = json.dumps(message, ensure_ascii=False)
        for ws in list(self.clients):
            try:
                await ws.send_text(text)
            except Exception:  # noqa: BLE001  切れたクライアントは外す
                self.clients.discard(ws)


class Server:
    def __init__(self):
        self.hub = Hub()
        self.bridge = make_bridge(os.environ.get('BRIDGE', 'auto'))
        self.interpreter = make_interpreter()
        self.picks: dict[str, dict] = {}   # request_id -> 最新の状態
        self.histories: dict[int, list] = {}   # 接続ごとの発話のやりとり (聞き返しの文脈)
        self._last_scene_push = 0.0
        self._scene_task: asyncio.Task | None = None

    async def start(self):
        await self.bridge.start(self.on_bridge_event)

    async def stop(self):
        await self.bridge.stop()

    # ---- ROS -> クライアント -------------------------------------------------
    async def on_bridge_event(self, event: dict):
        if event['type'] == 'scene':
            # 高い頻度で来ても SCENE_PUSH_INTERVAL より細かくは送らない (最後の 1 回は必ず送る)
            if self._scene_task is None or self._scene_task.done():
                wait = max(0.0, self._last_scene_push + SCENE_PUSH_INTERVAL - time.monotonic())
                self._scene_task = asyncio.create_task(self._push_scene(wait))
        elif event['type'] == 'place_targets':
            await self.hub.broadcast(event)
        elif event['type'] == 'pick_status':
            rid = event.get('request_id')
            if rid:
                entry = self.picks.setdefault(rid, {'request_id': rid})
                entry.update({k: v for k, v in event.items() if k != 'type'})
                entry['updated'] = time.time()
            await self.hub.broadcast(event)

    async def _push_scene(self, wait: float):
        if wait > 0:
            await asyncio.sleep(wait)
        self._last_scene_push = time.monotonic()
        await self.hub.broadcast({'type': 'scene', **self.bridge.scene})

    # ---- クライアント -> ROS -------------------------------------------------
    async def pick(self, object_id: str, source: str, place_id: str | None = None) -> dict:
        ids = {o['id'] for o in self.bridge.scene['objects']}
        if object_id.startswith(PLANNING_SCENE_PREFIX):
            object_id = object_id[len(PLANNING_SCENE_PREFIX):]
        if object_id not in ids:
            raise ValueError(f'箱 "{object_id}" は見つからない')
        place_id = place_id or None
        if place_id and place_id not in {str(t['id']) for t in self.bridge.place_targets}:
            raise ValueError(f'置き場所 "{place_id}" は見つからない')
        request = {
            'request_id': uuid.uuid4().hex[:8],
            'object_id': object_id,
            'planning_scene_id': PLANNING_SCENE_PREFIX + object_id,
            'place_id': place_id,
            'source': source,
        }
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status',
                  **{k: request[k] for k in ('request_id', 'object_id', 'place_id')},
                  'state': 'sent', 'message': f'{PICK_REQUEST_TOPIC} に送信'}
        if executors == 0:
            status['state'] = 'no_executor'
            status['message'] = (f'{PICK_REQUEST_TOPIC} に送信したが、受け取るノードがいない '
                                 '(pick_place.py が動いていない?)')
        self.picks[request['request_id']] = {**request, 'state': status['state'],
                                             'message': status['message'], 'updated': time.time()}
        while len(self.picks) > PICK_HISTORY_MAX:
            self.picks.pop(next(iter(self.picks)))
        await self.hub.broadcast(status)
        return status

    async def release(self, source: str) -> dict:
        """いま持っている箱をその場で離す指令"""
        request = {'request_id': uuid.uuid4().hex[:8], 'action': 'release', 'object_id': None,
                   'source': source}
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status', 'request_id': request['request_id'], 'object_id': None,
                  'state': 'no_executor' if executors == 0 else 'sent',
                  'message': f'{PICK_REQUEST_TOPIC} に release を送信'
                             + (' したが、受け取るノードがいない' if executors == 0 else '')}
        await self.hub.broadcast(status)
        return status

    def state(self) -> dict:
        return {
            'bridge': self.bridge.name,
            'interpreter': self.interpreter.name,
            'topics': {'objects': OBJECTS_TOPIC, 'place_targets': PLACE_TARGETS_TOPIC,
                       'pick_request': PICK_REQUEST_TOPIC, 'pick_status': PICK_STATUS_TOPIC},
            'pick_executors': self.bridge.pick_executor_count(),
            'clients': len(self.hub.clients),
            'scene': self.bridge.scene,
            'place_targets': self.bridge.place_targets,
            'picks': list(self.picks.values())[-10:],
        }

    async def utterance(self, ws: WebSocket, text: str):
        """発話を解釈して実行する。結果 (utterance_result) は全クライアントに配る。"""
        history = self.histories.setdefault(id(ws), [])
        command = await self.interpreter.interpret(text, self.bridge.scene,
                                                   self.bridge.place_targets, history)
        result = {'text': text, 'action': command.action, 'object_id': command.object_id,
                  'place_id': command.place_id, 'reply': command.reply}
        if not command.meta.get('error'):
            history.append(result)
            del history[:-HISTORY_MAX_TURNS]
        await self.hub.broadcast({'type': 'utterance_result', **result,
                                  'interpreter': self.interpreter.name, 'meta': command.meta})
        try:
            if command.action == 'pick' and command.object_id:
                await self.pick(command.object_id, source='utterance', place_id=command.place_id)
            elif command.action == 'release':
                await self.release(source='utterance')
        except ValueError as e:
            await ws.send_json({'type': 'error', 'message': str(e)})

    async def handle(self, ws: WebSocket, msg: dict):
        kind = msg.get('type')
        if kind == 'ping':
            await ws.send_json({'type': 'pong', 't': msg.get('t')})
        elif kind == 'get_info':
            await ws.send_json({'type': 'info', 'bridge': self.bridge.name,
                                'interpreter': self.interpreter.name,
                                'pick_executors': self.bridge.pick_executor_count()})
        elif kind == 'get_state':
            await ws.send_json({'type': 'hello', **self.state()})
        elif kind == 'pick':
            try:
                await self.pick(str(msg.get('object_id', '')), source=str(msg.get('source', 'ws')),
                                place_id=msg.get('place_id'))
            except ValueError as e:
                await ws.send_json({'type': 'error', 'message': str(e)})
        elif kind == 'release':
            await self.release(source=str(msg.get('source', 'ws')))
        elif kind == 'utterance':
            await self.utterance(ws, str(msg.get('text', '')).strip())
        else:
            await ws.send_json({'type': 'error', 'message': f'知らない type: {kind!r}'})


server = Server()


@asynccontextmanager
async def lifespan(_app: FastAPI):
    await server.start()
    yield
    await server.stop()


app = FastAPI(title='Robot AR debug server', lifespan=lifespan)


class PickBody(BaseModel):
    object_id: str
    place_id: str | None = None


@app.get('/api/state')
async def api_state():
    return server.state()


@app.post('/api/pick')
async def api_pick(body: PickBody):
    try:
        return await server.pick(body.object_id, source='http', place_id=body.place_id)
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e)) from e


@app.websocket('/ws')
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    server.hub.clients.add(ws)
    try:
        await ws.send_json({'type': 'hello', **server.state()})
        while True:
            raw = await ws.receive_text()
            try:
                msg = json.loads(raw)
                if not isinstance(msg, dict):
                    raise ValueError
            except ValueError:
                await ws.send_json({'type': 'error', 'message': 'JSON のオブジェクトを送ってください'})
                continue
            await server.handle(ws, msg)
    except WebSocketDisconnect:
        pass
    finally:
        server.hub.clients.discard(ws)
        server.histories.pop(id(ws), None)


@app.get('/')
async def index():
    return FileResponse(STATIC_DIR / 'index.html', headers={'Cache-Control': 'no-store'})


app.mount('/static', StaticFiles(directory=STATIC_DIR), name='static')
