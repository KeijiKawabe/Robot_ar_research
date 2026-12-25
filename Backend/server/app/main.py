"""FastAPI の WebSocket サーバー。

  GET  /            操作ページ (箱の一覧、Pick、発話テスト)
  GET  /real        カメラの確認ページ (RealSense の映像 + 検出結果 + 上から見た図)
  GET  /rviz        MoveIt (RViz) の確認ページ (Planning Scene の箱を link_base 基準で表示、カメラとの差)
  GET  /camera      ArUco の確認ページ (ブラウザのカメラを使う。ROS なし。camera_check.py)
  GET  /api/real/state        カメラと検出の状態     GET /api/real/stream.mjpg?view=debug|mask  映像
  GET  /api/rviz/state        Planning Scene の箱、手先の位置
  GET  /api/state   いまの状態 (箱の一覧など) を JSON で返す
  POST /api/pick    {"object_id": "box_red", "place_id": null} で Pick (& Place) 指令
  POST /api/hover   {"object_id": "box_red"} で箱の上空へ手先を動かす (つかまない)
  WS   /ws          双方向 (プロトコルは README.md)

起動:
  python3 -m app                 # rclpy があれば ROS、無ければ mock
  python3 -m app --bridge mock   # ROS なし (ダミーの箱)
"""
from __future__ import annotations

import asyncio
import html
import json
import logging
import math
import os
import re
import time
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import Depends, FastAPI, Header, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from . import camera_check
from .arrangement import move_order, move_target, observe, plan, relative_target
from .llm import make_interpreter
from .task_protocol import Command, HISTORY_MAX_TURNS, VERSION, task_event, validate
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
        self.requesters: dict[str, int] = {}   # 発話の request_id -> 接続。通り道の質問の相手を覚える
        self.route_questions: dict[int, dict] = {}   # 接続 -> 通り道を聞いている運搬の指令
        self._arranging = None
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
        elif event['type'] == 'scenario_switched':
            # 前のシナリオの会話や質問を、次の指示の解釈に混ぜない。
            self.histories.clear()
            self.route_questions.clear()
            self.requesters.clear()
        elif event['type'] == 'pick_status':
            rid = event.get('request_id')
            if rid:
                entry = self.picks.setdefault(rid, {'request_id': rid})
                entry.update({k: v for k, v in event.items() if k != 'type'})
                entry['updated'] = time.time()
                self._remember_route_question(entry)
                if entry.get('source') == 'utterance':
                    await self.hub.broadcast(task_event(
                        rid, 'execution', event.get('state', 'unknown'),
                        object_id=entry.get('object_id'), place_id=entry.get('place_id'),
                        reason=event.get('reason_code'), message=event.get('message', '')))
            await self.hub.broadcast(event)

    def _remember_route_question(self, entry):
        client = self.requesters.get(entry['request_id'])
        if client is None:
            return
        if entry.get('state') == 'needs_route':
            self.route_questions[client] = {k: entry.get(k) for k in ('object_id', 'place_id', 'place', 'message')}
        elif entry.get('state') == 'succeeded':
            self.route_questions.pop(client, None)

    async def _push_scene(self, wait: float):
        if wait > 0:
            await asyncio.sleep(wait)
        self._last_scene_push = time.monotonic()
        await self.hub.broadcast({'type': 'scene', **self.bridge.scene})

    # ---- クライアント -> ROS -------------------------------------------------
    def _check_busy(self):
        if self._arranging and self._arranging is not asyncio.current_task():
            raise ValueError('整列中です')

    async def _confirm_scene(self, before, moved):
        # 完了後の異なる2画像で姿勢が安定するまで待つ。
        since = time.time()
        deadline = time.monotonic() + 6
        previous = None
        while time.monotonic() < deadline:
            await asyncio.sleep(.05)
            scene = self.bridge.scene
            if (scene.get('stamp') or 0) <= since:
                continue
            since = scene['stamp']
            try:
                current = observe(scene)
            except ValueError:
                previous = None
                continue
            if current.keys() != before.keys():
                previous = None
                continue
            if any(b.size != before[k].size or (k != moved and not b.matches(before[k]))
                   for k, b in current.items()):
                raise ValueError('別の箱の位置またはサイズが変わりました')
            if previous and current[moved].matches(previous):
                return current
            previous = current[moved]
        raise ValueError('配置後の新しい観測を確認できません')

    async def _arrange(self, rid, command):
        self._check_busy()
        self._arranging = asyncio.current_task()
        try:
            boxes = observe(self.bridge.scene)
            targets = plan(boxes, command.object_ids, command.spacing)
            order = move_order(boxes, targets)
            for index, key in enumerate(order, 1):
                target = targets[key]
                for attempt in range(2):
                    child = uuid.uuid4().hex
                    await self.hub.broadcast(task_event(
                        rid, 'execution', 'arranging', object_id=key, step=index,
                        total=len(order), retry=bool(attempt), child_request_id=child))
                    latest = observe(self.bridge.scene)
                    if (latest.keys() != boxes.keys() or any(
                            b.size != boxes[k].size or not b.matches(boxes[k]) for k,b in latest.items())):
                        raise ValueError('計画後に箱の位置が変わりました')
                    if any(target.overlaps(b) for k,b in latest.items() if k != key):
                        raise ValueError('置き先が塞がっています')
                    if self.bridge.pick_executor_count() != 1:
                        raise ValueError('実行ノードが1つ必要です')
                    await self.pick(key, 'arrange', place_position=[target.x, target.y],
                                    request_id=child, align=True)
                    deadline = time.monotonic() + 120
                    while True:
                        status = self.picks.get(child, {})
                        if status.get('state') == 'succeeded':
                            break
                        if status.get('state') in ('failed', 'no_executor', 'needs_route'):
                            raise ValueError(status.get('message') or '配置失敗')
                        if time.monotonic() >= deadline:
                            raise ValueError('実行結果が不明です。ロボットを確認してください')
                        await asyncio.sleep(.05)
                    await self.hub.broadcast(task_event(rid, 'execution', 'verifying', object_id=key))
                    boxes = await self._confirm_scene(latest, key)
                    if boxes[key].matches(target):
                        break
                    if math.hypot(boxes[key].x-target.x, boxes[key].y-target.y) > .03:
                        raise ValueError('配置誤差が3cmを超えました')
                else:
                    raise ValueError('再配置後も位置または向きが許容差を超えています')
            if not all(boxes[k].matches(t) for k,t in targets.items()):
                raise ValueError('整列結果が許容差を超えています')
            await self.hub.broadcast(task_event(rid, 'execution', 'succeeded'))
        except ValueError as exc:
            await self.hub.broadcast(task_event(rid, 'execution', 'failed', message=str(exc)))
        finally:
            self._arranging = None

    async def pick(self, object_id: str, source: str, place_id: str | None = None,
                   place_position: list | None = None, *, request_id: str | None = None, align=False, route: str | None = None) -> dict:
        ids = {o['id'] for o in self.bridge.scene['objects']}
        if object_id.startswith(PLANNING_SCENE_PREFIX):
            object_id = object_id[len(PLANNING_SCENE_PREFIX):]
        if object_id not in ids:
            raise ValueError(f'箱 "{object_id}" は見つからない')
        place_id = place_id or None
        if place_id and place_id not in {str(t['id']) for t in self.bridge.place_targets}:
            raise ValueError(f'置き場所 "{place_id}" は見つからない')
        request = {
            'request_id': request_id or uuid.uuid4().hex[:8],
            'object_id': object_id,
            'planning_scene_id': PLANNING_SCENE_PREFIX + object_id,
            'place_id': place_id,
            'source': source,
        }
        if place_position is not None:
            # 置き場所を座標で指定 (Real ページのドラッグ & ドロップ)。箱の向きはいまのまま、机の上 (z = 0) に置く
            x, y = (float(v) for v in place_position[:2])
            if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 1.0 or abs(y) > 1.0:
                raise ValueError('置く位置が遠すぎる')
            box = next(o for o in self.bridge.scene['objects'] if o['id'] == object_id)
            request['place_id'] = None
            request['place'] = {'position': [round(x, 4), round(y, 4), 0.0],
                                'orientation': [0., 0., 0., 1.] if align else list(box.get('orientation') or [0.0, 0.0, 0.0, 1.0])}
        if route:
            request['route'] = route
        self._check_busy()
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
        if request_id:
            await self.hub.broadcast(task_event(request_id, 'dispatch', status['state'],
                                                object_id=status.get('object_id'),
                                                place_id=status.get('place_id')))
        await self.hub.broadcast(status)
        return status

    async def hover(self, object_id: str, source: str) -> dict:
        """箱の上空へ手先を動かす指令 (つかまない)"""
        if object_id.startswith(PLANNING_SCENE_PREFIX):
            object_id = object_id[len(PLANNING_SCENE_PREFIX):]
        if object_id not in {o['id'] for o in self.bridge.scene['objects']}:
            raise ValueError(f'箱 "{object_id}" は見つからない')
        request = {'request_id': uuid.uuid4().hex[:8], 'action': 'hover', 'object_id': object_id,
                   'planning_scene_id': PLANNING_SCENE_PREFIX + object_id, 'place_id': None, 'source': source}
        self._check_busy()
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status', 'request_id': request['request_id'], 'object_id': object_id,
                  'state': 'no_executor' if executors == 0 else 'sent',
                  'message': f'{PICK_REQUEST_TOPIC} に hover を送信'
                             + (' したが、受け取るノードがいない (pick_place.py が動いていない?)' if executors == 0 else '')}
        self.picks[request['request_id']] = {**request, 'state': status['state'],
                                             'message': status['message'], 'updated': time.time()}
        while len(self.picks) > PICK_HISTORY_MAX:
            self.picks.pop(next(iter(self.picks)))
        await self.hub.broadcast(status)
        return status

    async def release(self, source: str, *, request_id: str | None = None) -> dict:
        """いま持っている箱をその場で離す指令"""
        request = {'request_id': request_id or uuid.uuid4().hex[:8], 'action': 'release', 'object_id': None,
                   'source': source}
        self._check_busy()
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status', 'request_id': request['request_id'], 'object_id': None,
                  'state': 'no_executor' if executors == 0 else 'sent',
                  'message': f'{PICK_REQUEST_TOPIC} に release を送信'
                             + (' したが、受け取るノードがいない' if executors == 0 else '')}
        self.picks[request['request_id']] = {**request, 'state': status['state'],
                                             'message': status['message'], 'updated': time.time()}
        while len(self.picks) > PICK_HISTORY_MAX:
            self.picks.pop(next(iter(self.picks)))
        if request_id:
            await self.hub.broadcast(task_event(request_id, 'dispatch', status['state'],
                                                object_id=status.get('object_id'),
                                                place_id=status.get('place_id')))
        await self.hub.broadcast(status)
        return status

    async def home(self, source: str) -> dict:
        """InitialPose へ動く指令"""
        request = {'request_id': uuid.uuid4().hex[:8], 'action': 'home', 'object_id': None, 'source': source}
        self._check_busy()
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status', 'request_id': request['request_id'], 'object_id': None,
                  'state': 'no_executor' if executors == 0 else 'sent',
                  'message': f'{PICK_REQUEST_TOPIC} に home を送信'
                             + (' したが、受け取るノードがいない' if executors == 0 else '')}
        self.picks[request['request_id']] = {**request, 'state': status['state'],
                                             'message': status['message'], 'updated': time.time()}
        while len(self.picks) > PICK_HISTORY_MAX:
            self.picks.pop(next(iter(self.picks)))
        await self.hub.broadcast(status)
        return status

    async def jog(self, delta: list, source: str) -> dict:
        """手先を x, y, z へ少しだけ動かす指令 (delta = [dx, dy, dz] m)"""
        request = {'request_id': uuid.uuid4().hex[:8], 'action': 'jog', 'object_id': None,
                   'delta': [float(v) for v in delta], 'source': source}
        self._check_busy()
        executors = self.bridge.pick_executor_count()
        self.bridge.send_pick(request)
        status = {'type': 'pick_status', 'request_id': request['request_id'], 'object_id': None,
                  'state': 'no_executor' if executors == 0 else 'sent',
                  'message': f'{PICK_REQUEST_TOPIC} に jog を送信'
                             + (' したが、受け取るノードがいない' if executors == 0 else '')}
        self.picks[request['request_id']] = {**request, 'state': status['state'],
                                             'message': status['message'], 'updated': time.time()}
        while len(self.picks) > PICK_HISTORY_MAX:
            self.picks.pop(next(iter(self.picks)))
        await self.hub.broadcast(status)
        return status

    def state(self) -> dict:
        return {
            'bridge': self.bridge.name,
            'interpreter': self.interpreter.name,
            'interpreter_reason': getattr(self.interpreter, 'reason', None),
            'topics': {'objects': OBJECTS_TOPIC, 'place_targets': PLACE_TARGETS_TOPIC,
                       'pick_request': PICK_REQUEST_TOPIC, 'pick_status': PICK_STATUS_TOPIC},
            'pick_executors': self.bridge.pick_executor_count(),
            'clients': len(self.hub.clients),
            'scene': self.bridge.scene,
            'place_targets': self.bridge.place_targets,
            'picks': list(self.picks.values())[-10:],
        }

    def _require_destination(self, command: Command, source: str) -> Command:
        """Quest の音声と GhostAR では、置き場所の決まった運搬だけを実行に進める。"""
        ghost = os.getenv('GHOST_PREVIEW') == 'true'
        if source == 'quest':
            if command.action in ('release', 'arrange'):
                return Command('none', reason='unsupported', meta=command.meta,
                               reply='音声では、箱を1つずつ運ぶ指示に対応しています。')
            if command.action in ('pick', 'move') and MODE == 'real' and not ghost:
                # 聞き間違いをそのまま実機の動作にしない。
                return Command('none', reason='unsupported', meta=command.meta,
                               reply='実機を音声で動かすには、PC で make ghost を使って起動してください。')
        if ((ghost or source == 'quest') and command.action == 'pick'
                and not command.place_id and not command.reference_id):
            label = next((o.get('label') for o in self.bridge.scene['objects']
                          if o['id'] == command.object_id), None)
            return Command('clarify', object_id=command.object_id, reason='missing_place', meta=command.meta,
                           reply=f'{label}をどこに置きますか？' if label else 'どこに置きますか？')
        return command

    def _track(self, rid: str, ws: WebSocket):
        self.requesters[rid] = id(ws)
        while len(self.requesters) > PICK_HISTORY_MAX:
            self.requesters.pop(next(iter(self.requesters)))

    async def utterance(self, ws: WebSocket, text: str, *, acknowledge=False, view='top', source='web'):
        """発話を解釈して実行する。結果 (utterance_result) は全クライアントに配る。"""
        history = self.histories.setdefault(id(ws), [])
        question = self.route_questions.get(id(ws))
        rid = uuid.uuid4().hex
        if acknowledge:
            # 全体配信の中から送信元タブが自分の指令だけを追跡できるようにする。
            await ws.send_json({'type': 'utterance_ack', 'request_id': rid})
        await self.hub.broadcast(task_event(rid, 'interpretation', 'interpreting'))
        try:
            if self.bridge.name == 'mock':
                self.bridge.freeze_demo()
            initial_scene = {**self.bridge.scene, 'view': view, 'route_question': question}
            observed_at = time.time()
            command = await self.interpreter.interpret(text, initial_scene,
                                                       self.bridge.place_targets, history)
        except Exception:
            logging.getLogger('uvicorn.error').exception('発話の解釈に失敗 request_id=%s', rid)
            command = Command('none', reason='interpreter_error', reply='指示を解釈できませんでした。',
                              meta={'error': True})
        if command.action != 'none':
            checked = validate(command.decision(), self.bridge.scene, self.bridge.place_targets)
            checked.meta.update(command.meta)
            command = checked
        if command.action == 'release' and re.search(r'から.*離', text):
            command = Command('clarify', reason='unclear', reply='どの箱を何からどれだけ遠ざけますか？')
        # 相対配置を取りこぼしたときに、取るだけの指令や同名のゾーンへ変えない。
        if (command.action == 'pick' and not command.reference_id and not command.place_id and
                re.search(r'ずら|ズラ|近づ|近付|遠ざ|の間に|間へ|動か|移動させ', text)):
            command = Command('clarify', reason='unclear', reply='どの箱をどの方向へ何cm移しますか？')
        if (command.action == 'pick' and not command.reference_id and
                re.search(r'の(?:[0-9０-９.]+(?:cm|センチ|mm|ミリ|m|メートル))?(?:手前|奥|右|左)(?:隣|側)?に',
                          re.sub(r'\s', '', text), re.I)):
            command = Command('clarify', reason='unclear', reply='基準の箱と置く方向を確認してください')
        command = self._require_destination(command, source)
        if command.action == 'reroute' and not question:
            command = Command('none', reason='unsupported', reply='いま通り道を直す動きはありません。', meta=command.meta)
        result = {'text': text, 'request_id': rid, 'schema_version': VERSION, **command.decision()}
        if not command.meta.get('error') and command.reason != 'interpreter_error':
            history.append(result)
            del history[:-HISTORY_MAX_TURNS]
        state = {'arrange': 'resolved', 'pick': 'resolved', 'move': 'resolved', 'release': 'resolved',
                 'reroute': 'resolved', 'clarify': 'needs_input',
                 'none': 'ignored'}.get(command.action, 'invalid')
        if command.reason in ('invalid_response', 'interpreter_error'):
            state = 'error'
        await self.hub.broadcast(task_event(rid, 'interpretation', state, **command.decision()))
        await self.hub.broadcast({'type': 'utterance_result', **result,
                                  'interpreter': self.interpreter.name, 'meta': command.meta})
        try:
            if command.action == 'arrange':
                if sorted(o['id'] for o in initial_scene['objects']) != sorted(
                        o['id'] for o in self.bridge.scene['objects']):
                    raise ValueError('解釈中に箱の一覧が変わりました')
                await self._arrange(rid, command)
            elif command.action == 'reroute':
                self._track(rid, ws)
                place = question.get('place')
                await self.pick(question['object_id'], source='utterance', place_id=question['place_id'],
                                place_position=place and place['position'], request_id=rid, route=command.route)
            elif command.action in ('pick', 'move') and command.object_id:
                self.route_questions.pop(id(ws), None)
                position = None
                if command.action == 'move' or command.reference_id:
                    before = observe(initial_scene, now=observed_at)
                    latest = self.bridge.scene
                    current = observe(latest)
                    involved = {command.object_id, *command.object_ids}
                    if command.reference_id:
                        involved.add(command.reference_id)
                    if (before.keys() != current.keys() or not involved <= before.keys()
                            or any(before[k].size != current[k].size or not before[k].matches(current[k])
                                   for k in before)):
                        raise ValueError('解釈中に箱の位置または一覧が変わりました。もう一度指示してください')
                    if command.action == 'move':
                        target = move_target(current, command, latest.get('camera_to_base'))
                        if command.direction.startswith('screen_'):
                            previous = move_target(before, command, initial_scene.get('camera_to_base'))
                            if not previous.matches(target):
                                raise ValueError('映像の向きが変わりました。もう一度指示してください')
                    else:
                        target = relative_target(current, command)
                    position = [target.x, target.y]
                self._track(rid, ws)
                await self.pick(command.object_id, source='utterance', place_id=command.place_id,
                                place_position=position, request_id=rid)
            elif command.action == 'release':
                await self.release(source='utterance', request_id=rid)
        except ValueError as e:
            await self.hub.broadcast(task_event(rid, 'dispatch', 'rejected', message=str(e)))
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
            try:
                await self.release(source=str(msg.get('source', 'ws')))
            except ValueError as e:
                await ws.send_json({'type': 'error', 'message': str(e)})
        elif kind == 'utterance':
            await self.utterance(ws, str(msg.get('text', '')).strip(), acknowledge=msg.get('ack') is True,
                                 view='camera' if msg.get('view') == 'camera' else 'top',
                                 source='quest' if msg.get('source') == 'quest' else 'web')
        else:
            await ws.send_json({'type': 'error', 'message': f'知らない type: {kind!r}'})


server = Server()

# Bind browser commands to this particular run, including after a WebSocket reconnect.
ROBOT_IP = os.getenv('ROBOT_IP', '') if server.bridge.name == 'ros' else ''
MODE = 'mock' if server.bridge.name == 'mock' else ('real' if ROBOT_IP else 'simulation')
RUN_ID = uuid.uuid4().hex


def check_run(x_mangar_run: str | None = Header(None)):
    if x_mangar_run != RUN_ID and (MODE == 'real' or x_mangar_run is not None):
        raise HTTPException(409, '操作先が変わりました。ページを再読み込みしてください。')



@asynccontextmanager
async def lifespan(_app: FastAPI):
    await server.start()
    yield
    await server.stop()


app = FastAPI(title='Robot AR debug server', lifespan=lifespan)
app.include_router(camera_check.router)   # カメラ確認ページ (/camera)


class PickBody(BaseModel):
    object_id: str
    place_id: str | None = None
    place_position: list[float] | None = None    # [x, y] (link_base)。あれば place_id より優先


@app.get('/api/runtime')
async def runtime():
    return {'mode': MODE, 'robot_ip': ROBOT_IP, 'run_id': RUN_ID, 'starting': False,
            'ghost': os.getenv('GHOST_PREVIEW') == 'true'}


@app.get('/api/state')
async def api_state():
    return server.state()


@app.post('/api/pick', dependencies=[Depends(check_run)])
async def api_pick(body: PickBody):
    try:
        if body.place_position is not None and len(body.place_position) < 2:
            raise ValueError('place_position は [x, y]')
        return await server.pick(body.object_id, source='http', place_id=body.place_id,
                                 place_position=body.place_position)
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e)) from e


# ---- 確認ページ (/real, /rviz) ----------------------------------------------

def _page(name: str):
    label = {'simulation': 'Simulation · 仮想アーム', 'real': f'Real · 実機 {ROBOT_IP}', 'mock': 'Mock · ダミー'}[MODE]
    if os.getenv('GHOST_PREVIEW') == 'true':
        label = 'GhostAR · Quest 承認 → ' + label
    color = '#ffad80' if MODE == 'real' else '#79baff'
    badge = f'<strong id="runtime" data-run="{RUN_ID}" style="color:{color}">{html.escape(label)}</strong>'
    page = (STATIC_DIR / name).read_text(encoding='utf-8').replace('<header>', '<header>' + badge, 1)
    return HTMLResponse(page, headers={'Cache-Control': 'no-store'})


@app.get('/chat')
async def chat_page():
    return _page('chat.html')


@app.get('/real')
async def real_page():
    return _page('real.html')


@app.get('/rviz')
async def rviz_page():
    return _page('rviz.html')


@app.get('/api/real/state')
async def api_real_state():
    monitor = server.bridge.monitor
    picks = list(server.picks.values())
    return {'bridge': server.bridge.name, 'scene': server.bridge.scene,
            'camera': monitor.camera_state() if monitor else None,
            'place_targets': server.bridge.place_targets,
            'last_command': picks[-1] if picks else None}


class HoverBody(BaseModel):
    object_id: str


@app.post('/api/hover', dependencies=[Depends(check_run)])
async def api_hover(body: HoverBody):
    """箱の上空へ手先を動かす (つかまない)。Real ページの「上空へ」。"""
    try:
        return await server.hover(body.object_id, source='http')
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e)) from e


@app.post('/api/release', dependencies=[Depends(check_run)])
async def api_release():
    """いま持っている箱をその場で離す。Real ページの「離す」。"""
    try:
        return await server.release(source='http')
    except ValueError as e:
        raise HTTPException(status_code=409, detail=str(e)) from e


@app.post('/api/home', dependencies=[Depends(check_run)])
async def api_home():
    """InitialPose へ動く。Real ページの「Initial へ」。"""
    try:
        return await server.home(source='http')
    except ValueError as e:
        raise HTTPException(status_code=409, detail=str(e)) from e


class JogBody(BaseModel):
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0


@app.post('/api/jog', dependencies=[Depends(check_run)])
async def api_jog(body: JogBody):
    """手先を x, y, z へ少しだけ動かす [m]。Real ページの「手先を動かす」。"""
    if max(abs(body.dx), abs(body.dy), abs(body.dz)) > 0.10:
        raise HTTPException(status_code=400, detail='1 回に動かせるのは 10 cm まで')
    try:
        return await server.jog([body.dx, body.dy, body.dz], source='http')
    except ValueError as e:
        raise HTTPException(status_code=409, detail=str(e)) from e


@app.get('/api/real/stream.mjpg')
async def api_real_stream(view: str = 'debug'):
    """検出結果を描いた映像 (view=debug) か、色の範囲に入った画素 (view=mask) を MJPEG で流す。"""
    monitor = server.bridge.monitor
    if monitor is None:
        raise HTTPException(status_code=503, detail='ROS につながっていない (make mock では映像は出ない)')
    if view not in ('debug', 'mask'):
        raise HTTPException(status_code=400, detail='view は debug か mask')

    async def frames():
        last = -1
        while True:
            seq, jpeg = monitor.frame(view)
            if jpeg is not None and seq != last:
                last = seq
                yield (b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpeg)).encode()
                       + b'\r\n\r\n' + jpeg + b'\r\n')
            await asyncio.sleep(0.04)

    return StreamingResponse(frames(), media_type='multipart/x-mixed-replace; boundary=frame',
                             headers={'Cache-Control': 'no-store'})


@app.get('/api/rviz/state')
async def api_rviz_state():
    monitor = server.bridge.monitor
    return {'bridge': server.bridge.name, 'scene': server.bridge.scene,
            'scene_prefix': PLANNING_SCENE_PREFIX,
            'planning': monitor.planning_state() if monitor else None}


@app.websocket('/ws')
async def ws_endpoint(ws: WebSocket):
    run = ws.query_params.get('run')
    if run != RUN_ID and (MODE == 'real' or run is not None):
        await ws.close(code=1008)
        return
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
        server.route_questions.pop(id(ws), None)
        server.requesters = {k: v for k, v in server.requesters.items() if v != id(ws)}


@app.get('/')
async def index():
    return _page('index.html')


app.mount('/static', StaticFiles(directory=STATIC_DIR), name='static')
