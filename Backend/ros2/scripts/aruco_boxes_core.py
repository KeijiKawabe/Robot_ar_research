"""ArUco マーカーから箱の姿勢を求める部分 (ROS に依存しない。aruco_boxes.py が使う)。

  MarkerDetector  画像 -> [(マーカー ID, 4 隅の画素座標)]
  BoxConfig       マーカー ID -> 箱の定義 (id, 大きさ, マーカーの貼り方)。YAML から読む
  box_pose        マーカーの 4 隅 + カメラ内部パラメータ + カメラの外部パラメータ -> 箱の中心の姿勢
  BoxTracker      平滑化、見失い処理、把持中の箱の更新停止

座標の約束:
  - マーカー座標系: マーカーの中心が原点。印刷したマーカーを正しい向きで見て x = 右, y = 上, z = 手前
  - 箱の座標系: 箱の中心が原点。size = [x, y, z] の各辺。マーカーは上面 (+z の面) に貼る
  - 4x4 行列 T_a_b は「b 座標系の点を a 座標系に直す」変換
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np


# ---------- 回転の小道具 ----------

def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def make_T(R=None, t=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def quat_from_matrix(R):
    """回転行列 -> [x, y, z, w]"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q, dtype=float)
    return q / np.linalg.norm(q)


def matrix_from_quat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_angle(q1, q2):
    return 2.0 * math.acos(min(1.0, abs(float(np.dot(q1, q2)))))


# ---------- マーカー検出 ----------

class MarkerDetector:
    """OpenCV 4.5 系 (Ubuntu 22.04 の python3-opencv) と 4.7 以降の両方の API に対応。"""

    def __init__(self, dictionary='DICT_4X4_50'):
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('cv2.aruco が無い (python3-opencv か opencv-contrib-python を入れる)')
        dict_id = getattr(cv2.aruco, dictionary, None)
        if dict_id is None:
            raise ValueError(f'ArUco 辞書 {dictionary} は無い')
        self._new_api = hasattr(cv2.aruco, 'ArucoDetector')
        if self._new_api:
            self.dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        else:
            self.dictionary = cv2.aruco.Dictionary_get(dict_id)
            self._params = cv2.aruco.DetectorParameters_create()
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    def detect(self, gray):
        """-> [(marker_id, corners)]。corners は (4, 2) で 左上, 右上, 右下, 左下 の順。"""
        if self._new_api:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self._params)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64)) for i, c in zip(ids.flatten(), corners)]


def marker_pose_candidates(corners, marker_size, K, D=None):
    """マーカーの 4 隅 -> T_cam_marker の候補 (最大 2 つ、再投影誤差の小さい順)。

    正方形 1 枚の姿勢は、小さく写っているとき「傾きが逆」の解と区別しにくいので両方返す。
    """
    h = marker_size / 2.0
    obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        obj, np.asarray(corners, dtype=np.float64).reshape(4, 1, 2),
        np.asarray(K, dtype=np.float64).reshape(3, 3), D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    out = []
    for rvec, tvec in zip(rvecs[:n], tvecs[:n]):
        R, _ = cv2.Rodrigues(rvec)
        out.append(make_T(R, np.asarray(tvec).reshape(3)))
    return out


# ---------- 箱の定義 ----------

@dataclass
class BoxSpec:
    id: str
    size: tuple = (0.05, 0.05, 0.05)       # 箱の各辺 [m]
    marker_size: float = 0.04              # マーカーの黒い枠の外側の一辺 [m]
    marker_offset: tuple = (0.0, 0.0)      # 上面の中心から見たマーカー中心の位置 [m] (箱の x, y)
    marker_yaw: float = 0.0                # 箱の x 軸から見たマーカーの x 軸の向き [rad] (上から見て反時計回り)
    marker_thickness: float = 0.0          # マーカーを貼った板などの厚み [m]
    label: str = ''
    color: str = ''

    def T_box_marker(self):
        ox, oy = self.marker_offset
        return make_T(rot_z(self.marker_yaw), (ox, oy, self.size[2] / 2.0 + self.marker_thickness))


@dataclass
class BoxConfig:
    """マーカー ID -> BoxSpec。

    YAML の形 (config/aruco_boxes.yaml を参照):
      dictionary: DICT_4X4_50
      unknown_markers: auto        # auto = 未登録の ID も default の大きさで "box_<ID>" として出す / ignore = 無視
      default: {size: [0.05, 0.05, 0.05], marker_size: 0.04}
      boxes:
        3: {id: box_red, label: 赤い箱, size: [0.06, 0.04, 0.05], marker_size: 0.03}
    """
    dictionary: str = 'DICT_4X4_50'
    unknown_markers: str = 'auto'
    default: dict = field(default_factory=dict)
    boxes: dict = field(default_factory=dict)   # marker_id (int) -> BoxSpec

    @classmethod
    def from_dict(cls, data):
        data = data or {}
        default = dict(data.get('default') or {})
        cfg = cls(dictionary=str(data.get('dictionary', 'DICT_4X4_50')),
                  unknown_markers=str(data.get('unknown_markers', 'auto')),
                  default=default)
        if cfg.unknown_markers not in ('auto', 'ignore'):
            raise ValueError('unknown_markers は auto か ignore')
        for marker_id, entry in (data.get('boxes') or {}).items():
            cfg.boxes[int(marker_id)] = cfg._spec(int(marker_id), entry or {})
        ids = [b.id for b in cfg.boxes.values()]
        if len(ids) != len(set(ids)):
            raise ValueError('boxes の id が重複している')
        return cfg

    @classmethod
    def load(cls, path):
        import yaml
        with open(path, encoding='utf-8') as f:
            return cls.from_dict(yaml.safe_load(f))

    def _spec(self, marker_id, entry):
        e = {**self.default, **entry}
        size = tuple(float(v) for v in e.get('size', (0.05, 0.05, 0.05)))
        offset = tuple(float(v) for v in e.get('marker_offset', (0.0, 0.0)))
        if len(size) != 3 or len(offset) != 2:
            raise ValueError(f'マーカー {marker_id}: size は 3 つ、marker_offset は 2 つの数')
        return BoxSpec(id=str(e.get('id', f'box_{marker_id}')), size=size,
                       marker_size=float(e.get('marker_size', 0.04)), marker_offset=offset,
                       marker_yaw=math.radians(float(e.get('marker_yaw_deg', 0.0))),
                       marker_thickness=float(e.get('marker_thickness', 0.0)),
                       label=str(e.get('label', '')))

    def spec_for(self, marker_id):
        spec = self.boxes.get(marker_id)
        if spec is None and self.unknown_markers == 'auto':
            spec = self._spec(marker_id, {})
            self.boxes[marker_id] = spec
        return spec


# ---------- マーカーの姿勢 -> 箱の中心の姿勢 ----------

def box_pose(spec, candidates, T_base_cam, upright=True, table_z=None, max_tilt=math.radians(40.0)):
    """T_cam_marker の候補から、基準座標系 (link_base) での箱の中心の (position, quaternion[x,y,z,w]) を返す。

    upright=True (既定): 箱は机に水平に置かれている前提。
      - 候補のうちマーカーが上を向いているほうを選ぶ (傾きが逆の解を捨てる)
      - max_tilt より傾いていたら None (誤検出か、倒れた箱)
      - 向きは z 軸まわりの回転だけにする。中心はマーカー中心の真下に取る
      - table_z (机の高さ) を渡すと、マーカーの高さが分かるので、奥行きは PnP の値を使わず
        「カメラからマーカー中心へ向かう直線」と「マーカーの高さの水平面」の交点から位置を決める。
        小さく写ったマーカーは 4 隅が 0.3 画素ずれるだけで奥行きが 1 cm 近く変わるので、こちらのほうがずっと正確
        (箱を積んだ場合など、机に直接置かれていない箱には使えない)
    upright=False: マーカーの姿勢をそのまま箱の中心に直す (6DoF)。
    """
    if not candidates:
        return None
    cands = [T_base_cam @ T for T in candidates]
    if not upright:
        T_base_box = cands[0] @ np.linalg.inv(spec.T_box_marker())
        return T_base_box[:3, 3].copy(), quat_from_matrix(T_base_box[:3, :3])

    T = max(cands, key=lambda m: m[2, 2])       # マーカーの z 軸がいちばん上を向いている解
    if T[2, 2] < math.cos(max_tilt):
        return None
    yaw = math.atan2(T[1, 0], T[0, 0]) - spec.marker_yaw
    ox, oy = spec.marker_offset
    marker_pos = T[:3, 3]
    if table_z is not None:
        eye = T_base_cam[:3, 3]
        ray = marker_pos - eye
        marker_z = table_z + spec.size[2] + spec.marker_thickness
        # カメラがマーカーとほぼ同じ高さ (直線が水平に近い) のときは交点が不安定なので PnP の位置のまま
        if abs(ray[2]) > 0.2 * np.linalg.norm(ray) and (marker_z - eye[2]) / ray[2] > 0.0:
            marker_pos = eye + ray * (marker_z - eye[2]) / ray[2]
    pos = marker_pos - rot_z(yaw) @ np.array([ox, oy, spec.size[2] / 2.0 + spec.marker_thickness])
    if table_z is not None:
        pos[2] = table_z + spec.size[2] / 2.0
    return pos, np.array([0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])


# ---------- 平滑化・見失い・把持中の停止 ----------

class _Track:
    __slots__ = ('pos', 'quat', 'last_seen', 'hits', 'reset')

    def __init__(self, pos, quat, now):
        self.pos, self.quat, self.last_seen, self.hits, self.reset = pos, quat, now, 1, False


class BoxTracker:
    """箱ごとに姿勢を持ち、検出のたびに更新する。時刻は秒 (画像の時刻を渡す)。

    - 平滑化: 指数移動平均 (alpha)。jump_dist / jump_angle 以上動いたら箱が動いたとみなして即座に追従
    - 出し始め: min_hits 回続けて見えてから一覧に出す (1 フレームだけの誤検出を出さない)
    - 見失い: lost_timeout 秒見えなければ一覧から消す
    - 停止 (frozen): ロボットがつかみに行っている / つかんでいる箱は、最後の姿勢のまま更新も削除もしない。
      解除したときは、そこから lost_timeout 秒の猶予を与え、次に見えた姿勢へ即座に追従する
    """

    def __init__(self, alpha=0.3, jump_dist=0.03, jump_angle=0.35, lost_timeout=2.0, min_hits=3,
                 tentative_timeout=0.5):
        self.alpha, self.jump_dist, self.jump_angle = alpha, jump_dist, jump_angle
        self.lost_timeout, self.min_hits, self.tentative_timeout = lost_timeout, min_hits, tentative_timeout
        self._tracks = {}
        self._frozen = set()

    @property
    def frozen(self):
        return set(self._frozen)

    def set_frozen(self, keys, now):
        keys = set(keys)
        for key in self._frozen - keys:      # 解除された箱
            tr = self._tracks.get(key)
            if tr is not None:
                tr.last_seen = now
                tr.reset = True
        self._frozen = keys

    def update(self, key, pos, quat, now):
        if key in self._frozen:
            return
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        tr = self._tracks.get(key)
        if tr is None:
            self._tracks[key] = _Track(pos, quat, now)
            return
        if np.dot(tr.quat, quat) < 0.0:
            quat = -quat
        jumped = (np.linalg.norm(pos - tr.pos) > self.jump_dist
                  or quat_angle(tr.quat, quat) > self.jump_angle)
        if tr.reset or jumped:
            tr.pos, tr.quat, tr.reset = pos, quat, False
        else:
            tr.pos = tr.pos + self.alpha * (pos - tr.pos)
            q = tr.quat + self.alpha * (quat - tr.quat)
            tr.quat = q / np.linalg.norm(q)
        tr.last_seen = now
        tr.hits += 1

    def prune(self, now):
        """見失った箱を消す。消した key の一覧を返す。"""
        removed = []
        for key, tr in list(self._tracks.items()):
            if key in self._frozen:
                continue
            limit = self.lost_timeout if tr.hits >= self.min_hits else min(self.lost_timeout,
                                                                          self.tentative_timeout)
            if now - tr.last_seen > limit:
                del self._tracks[key]
                if tr.hits >= self.min_hits:
                    removed.append(key)
        return removed

    def observed_ids(self, now):
        """最後の画像で実測したものだけ。凍結と解除時の猶予を除く。"""
        return sorted(key for key, tr in self._tracks.items()
                      if key not in self._frozen and not tr.reset and tr.last_seen == now)

    def poses(self):
        """いま一覧に出す箱: key -> (position, quaternion)"""
        return {key: (tr.pos.copy(), tr.quat.copy()) for key, tr in self._tracks.items()
                if tr.hits >= self.min_hits}


def objects_message(config_specs, poses, frame_id):
    """scene_sync.py / Web サーバーが読む JSON (dict) を作る。config_specs: key -> BoxSpec"""
    objects = []
    for key in sorted(poses):
        spec = config_specs[key]
        pos, quat = poses[key]
        obj = {'id': spec.id,
               'size': [round(float(v), 4) for v in spec.size],
               'position': [round(float(v), 4) for v in pos],
               'orientation': [round(float(v), 5) for v in quat]}
        if spec.color:
            obj['color'] = spec.color
        if spec.label:
            obj['label'] = spec.label
        objects.append(obj)
    return {'frame_id': frame_id, 'objects': objects}
