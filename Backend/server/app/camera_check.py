"""カメラ確認ページ (/camera) のサーバー側。ROS なしで ArUco の検出と箱の位置を確かめる。

ブラウザがカメラ (または画像ファイル、テスト画像) の JPEG を WebSocket で送り、ここで
Backend/ros2/scripts/aruco_boxes_core.py (aruco_boxes.py と同じ計算) にかけて結果を返す。

  GET /camera                      画面
  GET /api/camera/info             OpenCV の有無、箱の定義 (config/aruco_boxes.yaml)
  GET /api/camera/sample.jpg       テスト画像 (合成)。正解は /api/camera/sample.json
  GET /api/camera/marker/{id}.png  印刷用マーカー (?size_mm=40&margin_mm=5)
  WS  /ws/camera                   バイナリ = JPEG 1 枚 -> {"type": "result", ...}
                                   テキスト = {"type": "settings", ...} / {"type": "reset"}

カメラの位置 (link_base <- カメラ) は、机の決まった位置に置いた基準マーカーから求める。
内部パラメータは、キャリブレーション値 (fx, fy, cx, cy) が無ければ水平画角からの概算。
ここでの結果は確認用で、ROS には何も出さない。
"""
from __future__ import annotations

import asyncio
import json
import math
import os
import sys
import time
from pathlib import Path

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response

STATIC_DIR = Path(__file__).parent / 'static'
router = APIRouter()

DEFAULT_SETTINGS = {
    'hfov_deg': 65.0,            # 水平画角 (キャリブレーション値が無いとき)
    'calib': None,               # {"fx", "fy", "cx", "cy", "width"} (width = キャリブレーションしたときの画像の幅)
    'reference': {               # 机に置いた基準マーカー (上向きに平らに置く)
        'enabled': True,
        'id': 49,
        'size': 0.08,                    # 黒い枠の一辺 [m]
        'position': [0.30, -0.25, 0.0],  # マーカー中心 [m] (link_base)
        'yaw_deg': 0.0,                  # link_base の x 軸から見たマーカーの右方向 (上から見て反時計回り)
    },
    'lock': False,               # true: カメラの位置を固定する (基準マーカーが隠れても続けられる)
    'table_z': 0.0,              # 机の上面の高さ [m]。None なら PnP の奥行きを使う
}

# テスト画像: カメラの置き方と箱の置き方 (正解)
SAMPLE_SIZE = (1280, 720)
SAMPLE_EYE, SAMPLE_TARGET = (0.42, -0.55, 0.60), (0.40, -0.05, 0.0)
SAMPLE_POSES = [((0.35, -0.10), 17.0), ((0.50, 0.08), -63.0), ((0.28, 0.16), 115.0), ((0.55, -0.12), 0.0)]


# ---------- aruco_boxes_core の読み込み ----------

def _scripts_dir() -> Path | None:
    here = Path(__file__).resolve()
    candidates = [os.environ.get('ARUCO_SCRIPTS_DIR'),
                  here.parents[2] / 'ros2' / 'scripts',     # リポジトリ: Backend/ros2/scripts
                  here.parents[2] / 'scripts']              # Docker: /home/ros/scripts
    for c in candidates:
        if c and (Path(c) / 'aruco_boxes_core.py').is_file():
            return Path(c)
    return None


_core = None
_core_error: str | None = None


def core():
    """aruco_boxes_core を返す。使えないときは RuntimeError (理由つき)。"""
    global _core, _core_error
    if _core is not None:
        return _core
    if _core_error is None:
        scripts = _scripts_dir()
        try:
            if scripts is None:
                raise RuntimeError('Backend/ros2/scripts/aruco_boxes_core.py が見つからない '
                                   '(環境変数 ARUCO_SCRIPTS_DIR で場所を指定できる)')
            if str(scripts) not in sys.path:
                sys.path.insert(0, str(scripts))
            import aruco_boxes_core
            import cv2
            if not hasattr(cv2, 'aruco'):
                raise RuntimeError('OpenCV に aruco が無い (pip install opencv-contrib-python-headless)')
            _core = aruco_boxes_core
            return _core
        except ImportError as e:
            _core_error = f'{e} (pip install -r requirements.txt で numpy / OpenCV / PyYAML を入れる)'
        except RuntimeError as e:
            _core_error = str(e)
    raise RuntimeError(_core_error)


def config_path() -> Path:
    return Path(os.environ.get('ARUCO_CONFIG') or (_scripts_dir() or Path('.')) / 'config' / 'aruco_boxes.yaml')


def load_config():
    c = core()
    path = config_path()
    return c.BoxConfig.load(path) if path.is_file() else c.BoxConfig.from_dict({})


def info() -> dict:
    try:
        c = core()
        import cv2
        cfg = load_config()
    except Exception as e:  # noqa: BLE001  設定ファイルの書き間違いも画面に出す
        return {'available': False, 'error': str(e), 'defaults': DEFAULT_SETTINGS}
    del c
    return {
        'available': True,
        'opencv': cv2.__version__,
        'config_path': str(config_path()),
        'dictionary': cfg.dictionary,
        'unknown_markers': cfg.unknown_markers,
        'boxes': [{'marker_id': mid, 'id': s.id, 'label': s.label, 'size': list(s.size),
                   'marker_size': s.marker_size} for mid, s in sorted(cfg.boxes.items())],
        'defaults': DEFAULT_SETTINGS,
    }


# ---------- 設定 ----------

def _num(value, default, lo=-math.inf, hi=math.inf):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) and lo <= v <= hi else default


def clean_settings(raw: dict) -> dict:
    """ブラウザから来た設定を、型と範囲を確かめて取り込む。おかしな値は既定値にする。"""
    d = DEFAULT_SETTINGS
    out = {'hfov_deg': _num(raw.get('hfov_deg'), d['hfov_deg'], 10.0, 170.0),
           'lock': bool(raw.get('lock', False)), 'calib': None}
    table_z = raw.get('table_z', d['table_z'])
    out['table_z'] = None if table_z is None or table_z == '' else _num(table_z, None, -5.0, 5.0)
    calib = raw.get('calib')
    if isinstance(calib, dict):
        vals = {k: _num(calib.get(k), None, 0.0, 1e5) for k in ('fx', 'fy', 'cx', 'cy', 'width')}
        if all(v is not None for v in vals.values()) and vals['fx'] > 1.0 and vals['fy'] > 1.0 and vals['width'] > 1.0:
            out['calib'] = vals
    ref, dref = raw.get('reference') if isinstance(raw.get('reference'), dict) else {}, d['reference']
    pos = ref.get('position') if isinstance(ref.get('position'), (list, tuple)) else []
    out['reference'] = {
        'enabled': bool(ref.get('enabled', dref['enabled'])),
        'id': int(_num(ref.get('id'), dref['id'], 0, 100000)),
        'size': _num(ref.get('size'), dref['size'], 0.005, 2.0),
        'position': [_num(pos[i] if i < len(pos) else None, dref['position'][i], -10.0, 10.0) for i in range(3)],
        'yaw_deg': _num(ref.get('yaw_deg'), dref['yaw_deg'], -360.0, 360.0),
    }
    return out


def camera_matrix(settings: dict, width: int, height: int):
    import numpy as np
    calib = settings.get('calib')
    if calib:
        s = width / calib['width']      # 送られてきた画像が縮小されていても合うように
        fx, fy, cx, cy = calib['fx'] * s, calib['fy'] * s, calib['cx'] * s, calib['cy'] * s
    else:
        fx = fy = (width / 2.0) / math.tan(math.radians(settings['hfov_deg']) / 2.0)
        cx, cy = width / 2.0, height / 2.0
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


# ---------- 1 接続ぶんの処理 ----------

class Session:
    def __init__(self):
        c = core()
        self.config = load_config()
        self.registered = set(self.config.boxes)       # YAML に書いてあったマーカー ID
        self.detector = c.MarkerDetector(self.config.dictionary)
        self.settings = clean_settings({})
        self.reset()

    def reset(self):
        self.tracker = core().BoxTracker()
        self.specs = {}
        self.T_base_cam = None

    def set_settings(self, raw: dict):
        new = clean_settings(raw)
        # カメラの位置や箱の高さに関わる設定が変わったら、求め直す
        if any(new[k] != self.settings[k] for k in ('reference', 'hfov_deg', 'calib', 'table_z')):
            self.reset()
        self.settings = new

    def _update_camera(self, corners, K):
        """基準マーカーの見え方から T_base_cam を更新する (lock 中で、もう求まっていれば変えない)。"""
        import numpy as np
        c, ref = core(), self.settings['reference']
        if self.settings['lock'] and self.T_base_cam is not None:
            return
        T_base_ref = c.make_T(c.rot_z(math.radians(ref['yaw_deg'])), ref['position'])
        cands = [T_base_ref @ np.linalg.inv(T) for T in c.marker_pose_candidates(corners, ref['size'], K)]
        if not cands:
            return
        prev = self.T_base_cam
        if prev is None:
            self.T_base_cam = cands[0]
            return
        # 傾きが逆の解に飛ばないよう、前回に近いほうを選ぶ。小さな揺れは平滑化する
        T = min(cands, key=lambda m: np.linalg.norm(m[:3, 3] - prev[:3, 3]))
        if np.linalg.norm(T[:3, 3] - prev[:3, 3]) > 0.05:
            T = cands[0]                       # カメラ (か基準マーカー) を動かした
            self.T_base_cam = T
            return
        a = 0.3
        q0, q1 = c.quat_from_matrix(prev[:3, :3]), c.quat_from_matrix(T[:3, :3])
        if np.dot(q0, q1) < 0.0:
            q1 = -q1
        q = q0 + a * (q1 - q0)
        self.T_base_cam = c.make_T(c.matrix_from_quat(q / np.linalg.norm(q)),
                                   prev[:3, 3] + a * (T[:3, 3] - prev[:3, 3]))

    def process(self, jpeg: bytes) -> dict:
        import cv2
        import numpy as np
        c = core()
        t0 = time.perf_counter()
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return {'type': 'error', 'message': '画像として読めない'}
        h, w = gray.shape[:2]
        K = camera_matrix(self.settings, w, h)
        ref = self.settings['reference']
        now = time.monotonic()
        detections = self.detector.detect(gray)

        ref_corners = next((cn for mid, cn in detections if ref['enabled'] and mid == ref['id']), None)
        if not ref['enabled']:
            self.T_base_cam = None
        elif ref_corners is not None:
            self._update_camera(ref_corners, K)
        elif not self.settings['lock']:
            self.T_base_cam = None             # 見えなくなったら、古いカメラ位置で座標を出し続けない
        T_base_cam = self.T_base_cam

        markers = []
        for mid, corners in sorted(detections, key=lambda d: d[0]):
            m = {'id': mid, 'corners': np.round(corners, 1).tolist()}
            if ref['enabled'] and mid == ref['id']:
                cands = c.marker_pose_candidates(corners, ref['size'], K)
                m.update(role='reference', distance=round(float(np.linalg.norm(cands[0][:3, 3])), 4))
                markers.append(m)
                continue
            spec = self.config.spec_for(mid)
            if spec is None:
                m.update(role='ignored')       # unknown_markers: ignore
                markers.append(m)
                continue
            cands = c.marker_pose_candidates(corners, spec.marker_size, K)
            m.update(role='box', box_id=spec.id, label=spec.label, registered=mid in self.registered,
                     distance=round(float(np.linalg.norm(cands[0][:3, 3])), 4), base=None)
            if T_base_cam is not None:
                pose = c.box_pose(spec, cands, T_base_cam, True, self.settings['table_z'])
                if pose is None:
                    m['tilted'] = True
                else:
                    self.specs[spec.id] = spec
                    self.tracker.update(spec.id, pose[0], pose[1], now)
                    m['base'] = [round(float(v), 4) for v in pose[0]]
                    m['yaw_deg'] = round(math.degrees(2.0 * math.atan2(pose[1][2], pose[1][3])), 1)
            markers.append(m)

        self.tracker.prune(now)
        objects = c.objects_message(self.specs, self.tracker.poses(), 'link_base')['objects']
        camera = None
        if T_base_cam is not None:
            camera = {'position': [round(float(v), 4) for v in T_base_cam[:3, 3]],
                      'forward': [round(float(v), 4) for v in T_base_cam[:3, 2]],     # 光軸の向き
                      'locked': bool(self.settings['lock'])}
        return {'type': 'result', 'size': [w, h], 'markers': markers, 'objects': objects, 'camera': camera,
                'reference_visible': ref_corners is not None,
                'intrinsics': {'fx': round(float(K[0, 0]), 1), 'fy': round(float(K[1, 1]), 1),
                               'source': 'calib' if self.settings['calib'] else 'hfov'},
                'ms': round((time.perf_counter() - t0) * 1000.0, 1)}


# ---------- テスト画像 (合成) ----------

def _look_at(eye, target):
    import numpy as np
    eye, target = np.array(eye, float), np.array(target, float)
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return core().make_T(np.column_stack([x, np.cross(z, x), z]), eye)


def sample_truth() -> dict:
    """テスト画像に写っている箱の正解 (/unity/scene/objects と同じ形) と、カメラ・基準マーカーの置き方。"""
    cfg = load_config()
    objects = []
    for (marker_id, spec), ((x, y), yaw) in zip(sorted(cfg.boxes.items()), SAMPLE_POSES):
        half = math.radians(yaw) / 2.0
        objects.append({'id': spec.id, 'marker_id': marker_id, 'size': list(spec.size),
                        'position': [x, y, spec.size[2] / 2.0],
                        'orientation': [0.0, 0.0, round(math.sin(half), 5), round(math.cos(half), 5)],
                        'yaw_deg': yaw})
    return {'objects': objects, 'camera_position': list(SAMPLE_EYE), 'size': list(SAMPLE_SIZE),
            'settings': DEFAULT_SETTINGS}


def render_sample() -> bytes:
    """基準マーカーと箱 (config の先頭から最大 4 個) を机に置いた画像を作る。既定の設定で正解が出る置き方。"""
    import cv2
    import numpy as np
    c = core()
    cfg = load_config()
    detector = c.MarkerDetector(cfg.dictionary)
    w, h = SAMPLE_SIZE
    K = camera_matrix(clean_settings({}), w, h)
    T_cam_base = np.linalg.inv(_look_at(SAMPLE_EYE, SAMPLE_TARGET))
    img = np.tile(np.linspace(150, 185, h, dtype=np.float32)[:, None], (1, w))   # 机 (少し明るさを変える)

    def project(T_base_obj, pts):
        cam = (T_cam_base @ T_base_obj @ np.c_[pts, np.ones(len(pts))].T).T[:, :3]
        uv = (K @ cam.T).T
        return (uv[:, :2] / uv[:, 2:3]).astype(np.float32)

    def paste_marker(T_base_marker, marker_id, size):
        px, border = 240, 30
        n = px + 2 * border
        tex = np.full((n, n), 255, np.uint8)
        gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        tex[border:-border, border:-border] = gen(detector.dictionary, marker_id, px)
        b = size * n / px / 2.0
        uv = project(T_base_marker, np.array([[-b, b, 0], [b, b, 0], [b, -b, 0], [-b, -b, 0]]))
        Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [n, 0], [n, n], [0, n]]), uv)
        warped = cv2.warpPerspective(tex, Hm, (w, h), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (w, h)) > 127
        img[mask] = warped[mask]

    ref = DEFAULT_SETTINGS['reference']
    paste_marker(c.make_T(c.rot_z(math.radians(ref['yaw_deg'])), ref['position']), ref['id'], ref['size'])
    # 奥の箱から描く (手前の箱が上に重なるように)
    truth = sorted(sample_truth()['objects'],
                   key=lambda o: -np.linalg.norm(np.array(o['position']) - SAMPLE_EYE))
    for o in truth:
        spec = cfg.boxes[o['marker_id']]
        T_base_box = c.make_T(c.rot_z(math.radians(o['yaw_deg'])), o['position'])
        sx, sy, sz = (v / 2.0 for v in spec.size)
        top = [[-sx, sy, sz], [sx, sy, sz], [sx, -sy, sz], [-sx, -sy, sz]]
        bottom = [[x, y, -sz] for x, y, _ in top]
        for i, shade in ((0, 70), (1, 95), (2, 80), (3, 105)):          # 側面
            quad = np.array([top[i], top[(i + 1) % 4], bottom[(i + 1) % 4], bottom[i]])
            cv2.fillConvexPoly(img, project(T_base_box, quad).astype(np.int32), float(shade), cv2.LINE_AA)
        cv2.fillConvexPoly(img, project(T_base_box, np.array(top)).astype(np.int32), 125.0, cv2.LINE_AA)
        paste_marker(T_base_box @ spec.T_box_marker(), o['marker_id'], spec.marker_size)

    rng = np.random.default_rng(1)
    img = cv2.GaussianBlur(img, (3, 3), 0) + rng.normal(0.0, 2.0, img.shape).astype(np.float32)
    ok, buf = cv2.imencode('.jpg', np.clip(img, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
    return buf.tobytes()


# ---------- HTTP / WebSocket ----------

@router.get('/camera')
async def camera_page():
    return FileResponse(STATIC_DIR / 'camera.html', headers={'Cache-Control': 'no-store'})


@router.get('/api/camera/info')
async def api_info():
    return info()


def _require_core():
    try:
        core()
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e)) from e


@router.get('/api/camera/sample.jpg')
async def api_sample():
    _require_core()
    data = await asyncio.to_thread(render_sample)
    return Response(data, media_type='image/jpeg', headers={'Cache-Control': 'no-store'})


@router.get('/api/camera/sample.json')
async def api_sample_truth():
    _require_core()
    return sample_truth()


@router.get('/api/camera/marker/{marker_id}.png')
async def api_marker(marker_id: int, size_mm: float = 40.0, margin_mm: float = 5.0, dpi: int = 300):
    _require_core()
    import cv2
    import numpy as np
    if not (5.0 <= size_mm <= 500.0 and 0.0 <= margin_mm <= 100.0 and 72 <= dpi <= 1200):
        raise HTTPException(status_code=400, detail='size_mm は 5-500、margin_mm は 0-100、dpi は 72-1200')
    dictionary = core().MarkerDetector(load_config().dictionary).dictionary
    px, margin = round(size_mm / 25.4 * dpi), round(margin_mm / 25.4 * dpi)
    gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    try:
        marker = gen(dictionary, marker_id, px)
    except cv2.error as e:
        raise HTTPException(status_code=404, detail=f'マーカー ID {marker_id} はこの辞書に無い') from e
    canvas = np.full((px + 2 * margin, px + 2 * margin), 255, np.uint8)
    canvas[margin:margin + px, margin:margin + px] = marker
    _, buf = cv2.imencode('.png', canvas)
    return Response(buf.tobytes(), media_type='image/png')


@router.websocket('/ws/camera')
async def ws_camera(ws: WebSocket):
    await ws.accept()
    state = info()
    await ws.send_json({'type': 'info', **state})
    if not state['available']:
        await ws.close()
        return
    session = Session()
    try:
        while True:
            msg = await ws.receive()
            if msg['type'] == 'websocket.disconnect':
                break
            if msg.get('bytes') is not None:
                if len(msg['bytes']) > 8 * 1024 * 1024:
                    await ws.send_json({'type': 'error', 'message': '画像が大きすぎる (8 MB まで)'})
                    continue
                try:
                    result = await asyncio.to_thread(session.process, msg['bytes'])
                except Exception as e:  # noqa: BLE001  1 枚の失敗で接続を切らない
                    result = {'type': 'error', 'message': f'処理に失敗: {e!r}'}
                await ws.send_text(json.dumps(result, ensure_ascii=False))
            elif msg.get('text') is not None:
                try:
                    data = json.loads(msg['text'])
                except ValueError:
                    continue
                if not isinstance(data, dict):
                    continue
                if data.get('type') == 'settings':
                    session.set_settings(data)
                    await ws.send_json({'type': 'settings', **session.settings})
                elif data.get('type') == 'reset':
                    session.reset()
    except WebSocketDisconnect:
        pass
