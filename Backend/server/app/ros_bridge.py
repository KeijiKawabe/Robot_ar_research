"""サーバーと ROS 2 の橋渡し。

実装は 2 つあり、どちらも同じインターフェース (Bridge) を持つ。
  RosBridge  : rclpy を別スレッドで回し、ROS のトピックを直接読む/出す (Docker の中で使う)
  MockBridge : ROS なしで動くダミー。箱を 3 つ出し、Pick は数秒で成功したことにする (UI の確認用)

ROS 側のインターフェース (すべて std_msgs/String の JSON):
  購読  /unity/scene/objects  {"frame_id", "objects":[{"id","label"(任意),"size","position","orientation"}]}
        (Unity -> scene_sync.py と同じトピック。Planning Scene 上の id は "unity/<id>")
  購読  /scene/place_targets  置き場所の一覧 (place_targets.py が出す。transient_local)
        {"frame_id", "targets":[{"id","label","size":[前後,左右,高さ],"position"(置いた箱の底面中心),"orientation"}]}
  配信  /pick/request         {"request_id", "object_id", "planning_scene_id", "place_id", "source"}
        place_id は置き場所の id。指定が無いとき (Pick だけ) は null
        {"request_id", "action": "release"} は「持っている箱をその場で離す」
  購読  /pick/status          {"request_id", "object_id", "state", "message"}
        state: accepted | planning | moving | grasping | placing | succeeded | failed (文字列は自由。
        succeeded / failed で終了とみなす)

/pick/request を受けて動かすのは Backend/ros2/scripts/pick_place.py。
"""
from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from typing import Awaitable, Callable, Optional

OBJECTS_TOPIC = '/unity/scene/objects'
PLACE_TARGETS_TOPIC = '/scene/place_targets'
PICK_REQUEST_TOPIC = '/pick/request'
PICK_STATUS_TOPIC = '/pick/status'
SCENARIO_STATUS_TOPIC = '/scenario/status'
PLANNING_SCENE_PREFIX = 'unity/'

EventHandler = Callable[[dict], Awaitable[None]]


class Bridge:
    """共通部分。イベントは asyncio 側のハンドラに {"type": ..., ...} の dict で渡す。"""

    name = 'base'

    def __init__(self):
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._handler: Optional[EventHandler] = None
        self.scene: dict = {'frame_id': 'link_base', 'objects': [], 'stamp': None}
        self.place_targets: list = []
        self.monitor = None     # 確認ページ (/real, /rviz) 用。ROS があるときだけ (monitor.RosMonitor)

    async def start(self, handler: EventHandler):
        self._loop = asyncio.get_running_loop()
        self._handler = handler

    async def stop(self):
        pass

    def send_pick(self, request: dict) -> None:
        raise NotImplementedError

    def pick_executor_count(self) -> Optional[int]:
        """/pick/request を購読しているノードの数。分からないときは None。"""
        return None

    # 別スレッドからも呼べる
    def _emit(self, event: dict):
        if self._loop is None or self._handler is None:
            return
        asyncio.run_coroutine_threadsafe(self._handler(event), self._loop)

    def _set_scene(self, data: dict):
        objects = []
        for o in data.get('objects', []):
            try:
                extra = {k: str(o[k]) for k in ('label', 'color', 'description') if o.get(k)}
                objects.append({
                    'observed': 'observed_ids' not in data or o['id'] in data['observed_ids'],
                    **extra,   # LLM 用の呼び名など (Unity 側が付けていれば)
                    'id': str(o['id']),
                    'planning_scene_id': PLANNING_SCENE_PREFIX + str(o['id']),
                    'size': [float(v) for v in o['size']][:3],
                    'position': [float(v) for v in o['position']][:3],
                    'orientation': [float(v) for v in o.get('orientation', [0, 0, 0, 1])][:4],
                })
            except (KeyError, TypeError, ValueError):
                continue
        self.scene = {
            'frame_id': data.get('frame_id') or 'link_base',
            'objects': objects,
            'image_stamp': data.get('image_stamp'),
            'camera_to_base': data.get('camera_to_base'),
            'yaw_measured': data.get('yaw_measured', True),
            'stamp': (self.scene['stamp'] if data.get('image_stamp') is not None
                      and data['image_stamp'] == self.scene.get('image_stamp') else time.time()),
        }
        self._emit({'type': 'scene', **self.scene})


    def _set_place_targets(self, data):
        if not isinstance(data, dict) or not isinstance(data.get('targets'), list):
            return
        targets = [t for t in data['targets'] if isinstance(t, dict) and 'id' in t]
        if targets != self.place_targets:
            self.place_targets = targets
            self._emit({'type': 'place_targets', 'targets': targets})


class RosBridge(Bridge):
    name = 'ros'

    def __init__(self):
        super().__init__()
        self._node = None
        self._thread: Optional[threading.Thread] = None
        self._pick_pub = None

    async def start(self, handler: EventHandler):
        await super().start(handler)
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._String = String
        if not rclpy.ok():
            try:  # Ctrl+C は uvicorn に任せる (rclpy にシグナルを取らせない)
                from rclpy.signals import SignalHandlerOptions
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            except (ImportError, TypeError):
                rclpy.init()
        self._node = rclpy.create_node('debug_web_server')
        self._node.create_subscription(String, OBJECTS_TOPIC, self._on_objects, 10)
        self._node.create_subscription(String, PICK_STATUS_TOPIC, self._on_pick_status, 10)
        self._node.create_subscription(String, SCENARIO_STATUS_TOPIC, self._on_scenario, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node.create_subscription(String, PLACE_TARGETS_TOPIC, self._on_place_targets, latched)
        self._pick_pub = self._node.create_publisher(String, PICK_REQUEST_TOPIC, 10)
        from .monitor import RosMonitor
        self.monitor = RosMonitor(self._node)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, name='rclpy-spin', daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            self._executor.spin()
        except Exception:  # noqa: BLE001  終了時の例外は無視
            pass

    async def stop(self):
        if self._node is None:
            return
        self._executor.shutdown(timeout_sec=1.0)
        self._node.destroy_node()
        self._rclpy.try_shutdown()

    def _on_objects(self, msg):
        try:
            self._set_scene(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_place_targets(self, msg):
        try:
            self._set_place_targets(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_pick_status(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(data, dict):
            self._emit({'type': 'pick_status', **data})

    def _on_scenario(self, msg):
        if json.loads(msg.data).get('switched'):
            self._emit({'type': 'scenario_switched'})

    def send_pick(self, request: dict) -> None:
        self._pick_pub.publish(self._String(data=json.dumps(request, ensure_ascii=False)))

    def pick_executor_count(self) -> Optional[int]:
        return self._node.count_subscribers(PICK_REQUEST_TOPIC)


class MockBridge(Bridge):
    """ROS なしで UI とプロトコルを確かめるためのダミー。"""

    name = 'mock'

    def __init__(self):
        super().__init__()
        self._task: Optional[asyncio.Task] = None
        self._picks: set = set()
        self._held: Optional[str] = None
        self._placed = {}

    async def start(self, handler: EventHandler):
        await super().start(handler)
        self._task = asyncio.create_task(self._run())

    async def stop(self):
        for t in [self._task, *self._picks]:
            if t:
                t.cancel()

    async def _run(self):
        t0 = time.time()
        self._set_place_targets({'frame_id': 'link_base', 'targets': [
            {'id': 'zone_a', 'label': 'ゾーン A', 'size': [0.12, 0.12, 0.05],
             'position': [0.30, 0.35, 0.0], 'orientation': [0, 0, 0, 1]},
            {'id': 'zone_b', 'label': 'ゾーン B', 'size': [0.10, 0.16, 0.05],
             'position': [0.30, -0.35, 0.0], 'orientation': [0, 0, 0.2588, 0.9659]},
        ]})
        while True:
            t = time.time() - t0
            yaw = 0.4 * math.sin(t * 0.3)
            objects = [
                {'id': 'box_red', 'label': '赤い箱', 'size': [0.05, 0.05, 0.05], 'position': [0.40, 0.15, 0.025]},
                {'id': 'box_green', 'label': '緑の箱', 'size': [0.06, 0.04, 0.05],
                 'position': [0.35 + 0.05 * math.sin(t * 0.5), -0.10, 0.025],
                 'orientation': [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]},
                {'id': 'box_blue', 'label': '青い箱', 'size': [0.05, 0.08, 0.04], 'position': [0.50, 0.00, 0.02]},
            ]
            self._set_scene({'frame_id': 'link_base',
                             'objects': [{**o, **self._placed.get(o['id'], {})}
                                         for o in objects if o['id'] != self._held]})
            await asyncio.sleep(0.2)

    def freeze_demo(self):
        if self._task is None:
            return
        # 発話の解釈中にデモの緑の箱が勝手に動くと、送信直前の再検査に失敗する。
        for obj in self.scene['objects']:
            self._placed.setdefault(obj['id'], {k: obj[k] for k in ('position', 'orientation')})

    def send_pick(self, request: dict) -> None:
        if request.get('source') == 'arrange':
            self.freeze_demo()
        task = asyncio.create_task(self._fake_pick(request))
        self._picks.add(task)
        task.add_done_callback(self._picks.discard)

    def pick_executor_count(self) -> Optional[int]:
        return 1

    async def _fake_pick(self, request: dict):
        if request.get('action') == 'release':
            self._emit({'type': 'pick_status', 'request_id': request['request_id'], 'object_id': None,
                        'state': 'succeeded', 'message': '(mock) 離した'})
            return
        base = {'type': 'pick_status', 'request_id': request['request_id'],
                'object_id': request['object_id']}
        if request.get('action') == 'hover':
            for state in ('accepted', 'planning', 'moving'):
                self._emit({**base, 'state': state, 'message': '(mock)'})
                await asyncio.sleep(0.7)
            self._emit({**base, 'state': 'succeeded', 'message': '(mock) 箱の上空にいる'})
            return
        states = ['accepted', 'planning', 'moving', 'grasping']
        if request.get('place_id') or request.get('place'):
            states.append('placing')
        for state in states:
            self._emit({**base, 'state': state, 'message': '(mock)'})
            await asyncio.sleep(0.7)
        if request.get('place'):
            key = request['object_id']
            box = next(o for o in self.scene['objects'] if o['id'] == key)
            x, y, z = request['place']['position']
            self._placed[key] = {'position': [x, y, z+box['size'][2]/2],
                                 'orientation': request['place']['orientation']}
            self._emit({**base, 'state': 'succeeded', 'message': '(mock) 配置しました'})
            return
        self._held = request['object_id']
        self._emit({**base, 'state': 'succeeded', 'message': '(mock) 3 秒後に箱を戻す'})
        await asyncio.sleep(3.0)
        self._held = None


def make_bridge(mode: str = 'auto') -> Bridge:
    """mode: ros | mock | auto (rclpy が import できれば ros、できなければ mock)"""
    if mode == 'mock':
        return MockBridge()
    if mode == 'ros':
        return RosBridge()
    try:
        import rclpy  # noqa: F401
    except ImportError:
        return MockBridge()
    return RosBridge()
