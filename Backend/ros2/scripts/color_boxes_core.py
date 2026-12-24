"""色 (赤・緑・青など) で箱を見つけ、机の上の位置と向きを求める部分 (ROS に依存しない。color_boxes.py が使う)。

  ColorConfig        色ごとの箱の定義 (id, label, 大きさ, HSV の範囲)。YAML から読む (config/color_boxes.yaml)
  ColorBoxDetector   画像 (BGR) + カメラの内部・外部パラメータ -> [(箱の key, BoxSpec, 位置, 向き, 輪郭)]
  ReferenceCamera    机に置いた基準 ArUco マーカーから、カメラの位置 T_base_cam を求める (TF の代わり)

位置の求め方:
  箱は机 (高さ table_z) に水平に置かれていて、大きさは設定で分かっている前提。
  色の領域の輪郭の各点を「カメラからの直線」と「箱の上面の高さの水平面」の交点に直すと、上面はそのままの形と
  大きさで写る。側面は上面よりカメラ寄りにはみ出すので、はみ出していない側 (カメラから遠い側) の辺を基準に、
  設定の大きさの長方形を当てはめて中心を決める (fit_box_on_plane)。そのあと、側面まで含めた箱の輪郭を同じ面に
  写したものと、写った領域の重なりが最大になるように位置と向きを直す (refine_box)。
  向きは z 軸まわりだけ (箱の向きは 180° 回しても同じ)。

座標の約束は aruco_boxes_core.py と同じ (T_a_b は b 座標系の点を a 座標系に直す 4x4 行列、カメラは光学座標系)。
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from aruco_boxes_core import BoxSpec, make_T, marker_pose_candidates, matrix_from_quat, quat_from_matrix, rot_z


# ---------- 設定 ----------

@dataclass
class ColorSpec:
    name: str                     # 色の名前 (red など)。設定ファイルのキー
    box: BoxSpec                  # id, label, size
    hsv: list                     # [((h, s, v) の下限, (h, s, v) の上限), ...]。OpenCV の H は 0-179
    max_count: int = 1            # この色の箱をいくつまで出すか。2 個目からは id に _2, _3 ... を付ける


@dataclass
class ColorConfig:
    """YAML の形 (config/color_boxes.yaml を参照):
      default: {size: [0.05, 0.05, 0.05], min_area_px: 300}
      colors:
        red: {id: box_red, label: 赤い箱, hsv: [[[0, 120, 70], [10, 255, 255]], [[170, 120, 70], [179, 255, 255]]]}
    """
    colors: list = field(default_factory=list)      # [ColorSpec]
    min_area_px: float = 300.0       # これより小さい色の領域は無視 [画素]
    blur: int = 5                    # 色を判定する前のぼかし (奇数、0 で無し)
    morph: int = 3                   # 小さなノイズを消す処理 (opening) の大きさ [画素] (0 で無し)
    close: int = 9                   # 箱の中の穴やリボンの切れ目をふさぐ処理 (closing) の大きさ [画素] (0 で無し)
    size_tolerance: float = 0.5      # 当てはめた領域が設定の大きさからこれ以上 (比で) 外れたら箱ではないとみなす
    skip_border: bool = True         # 画像の端にかかった領域は使わない (見えていない部分があるので位置がずれる)
    min_overlap: float = 0.6         # 箱の輪郭 (側面込み) と写った領域の重なり (IoU) がこれ未満なら箱ではないとみなす
    fixed_yaw: float = None          # 箱の向き [rad] を決め打ちする (None なら画像から求める)。0 = 辺が link_base の x, y 軸に平行

    @classmethod
    def from_dict(cls, data):
        data = data or {}
        default = dict(data.get('default') or {})
        cfg = cls(min_area_px=float(default.get('min_area_px', 300.0)),
                  min_overlap=float(default.get('min_overlap', 0.6)),
                  blur=int(default.get('blur', 5)),
                  morph=int(default.get('morph', 3)),
                  close=int(default.get('close', 9)),
                  size_tolerance=float(default.get('size_tolerance', 0.5)),
                  skip_border=bool(default.get('skip_border', True)),
                  fixed_yaw=(None if default.get('fixed_yaw_deg') is None
                             else math.radians(float(default['fixed_yaw_deg']))))
        for name, entry in (data.get('colors') or {}).items():
            e = {**default, **(entry or {})}
            size = tuple(float(v) for v in e.get('size', (0.05, 0.05, 0.05)))
            if len(size) != 3 or min(size) <= 0.0:
                raise ValueError(f'{name}: size は正の数 3 つ')
            ranges = []
            for r in e.get('hsv') or []:
                lo, hi = (tuple(int(v) for v in r[0]), tuple(int(v) for v in r[1]))
                if len(lo) != 3 or len(hi) != 3:
                    raise ValueError(f'{name}: hsv は [[h, s, v], [h, s, v]] の組のリスト')
                ranges.append((lo, hi))
            if not ranges:
                raise ValueError(f'{name}: hsv が無い')
            box = BoxSpec(id=str(e.get('id', f'box_{name}')), size=size, color=str(name), label=str(e.get('label', '')))
            cfg.colors.append(ColorSpec(name=str(name), box=box, hsv=ranges, max_count=int(e.get('max_count', 1))))
        ids = [c.box.id for c in cfg.colors]
        if len(ids) != len(set(ids)):
            raise ValueError('colors の id が重複している')
        return cfg

    @classmethod
    def load(cls, path):
        import yaml
        with open(path, encoding='utf-8') as f:
            return cls.from_dict(yaml.safe_load(f))


# ---------- 画素 -> 机の上の点 ----------

def pixels_to_plane(points, K, D, T_base_cam, z):
    """画素座標 (N, 2) を、カメラからの直線と水平面 (高さ z) の交点 (N, 2) [x, y] に直す。
    交わらない (面がカメラの後ろ側 / 直線が水平) 点は NaN。"""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
    D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64)
    norm = cv2.undistortPoints(pts, np.asarray(K, dtype=np.float64), D).reshape(-1, 2)
    rays_cam = np.column_stack([norm, np.ones(len(norm))])
    rays = rays_cam @ T_base_cam[:3, :3].T
    eye = T_base_cam[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (z - eye[2]) / rays[:, 2]
    out = eye[:2] + rays[:, :2] * t[:, None]
    out[~(t > 0.0)] = np.nan
    return out


def fit_box_on_plane(pts, size_xy, cam_xy):
    """上面の高さの面に直した輪郭の点 (N, 2) に、大きさ size_xy (箱の x, y) の長方形を当てはめる。
    -> (中心 [x, y], yaw [rad], 当てはめた領域の大きさ [長さ, 長さ]) 。点が足りなければ None"""
    pts = np.asarray(pts, dtype=np.float64)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 3:
        return None
    (_, _), (w, h), angle = cv2.minAreaRect(pts.astype(np.float32))
    a = math.radians(angle)
    u = np.array([math.cos(a), math.sin(a)])      # 長さ w の辺の向き
    v = np.array([-u[1], u[0]])                   # 長さ h の辺の向き
    sx, sy = size_xy
    if (w >= h) != (sx >= sy):                    # 長い辺どうしを合わせる
        u, v = v, -u
    yaw = math.atan2(u[1], u[0])
    center = np.zeros(2)
    extents = []
    for axis, s in ((u, sx), (v, sy)):
        proj = pts @ axis
        lo, hi = float(proj.min()), float(proj.max())
        extents.append(hi - lo)
        mid = (lo + hi) / 2.0
        if hi - lo <= s * 1.05:
            c = mid                                   # はみ出しが無い (カメラがほぼ真上)
        elif mid > float(np.dot(cam_xy, axis)):
            c = hi - s / 2.0                          # カメラは - 側。+ 側の辺が本当の上面の辺
        else:
            c = lo + s / 2.0
        center += c * axis
    # 箱の向きは 180° 回しても同じなので -90°..90° にそろえる
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    return center, yaw, extents


def silhouette_on_plane(center, yaw, size, eye, table_z):
    """箱 (机の上、中心 xy、向き yaw) の 8 つの角を、カメラから見て上面の高さの面に写した点の凸包 (M, 2)。
    画像に写る箱の輪郭を上面の高さの面に直したものと同じ形になる。"""
    sx, sy, sz = size
    z_top = table_z + sz
    R = rot_z(yaw)[:2, :2]
    pts = []
    for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        xy = np.asarray(center) + R @ np.array([dx * sx / 2.0, dy * sy / 2.0])
        pts.append(xy)                                            # 上面の角はそのまま
        s = (z_top - eye[2]) / (table_z - eye[2])                  # 底面の角を、カメラからの直線で上面の高さへ
        pts.append(eye[:2] + (xy - eye[:2]) * s)
    return cv2.convexHull(np.array(pts, np.float32)).reshape(-1, 2)


def _iou(a, b):
    inter, _ = cv2.intersectConvexConvex(a, b)
    union = cv2.contourArea(a) + cv2.contourArea(b) - inter
    return inter / union if union > 0.0 else 0.0


def refine_box(pts, center, yaw, size, eye, table_z, fixed_yaw=False):
    """当てはめた箱の位置と向きを、写った領域と箱の輪郭 (側面込み) の重なりが最大になるように直す。
    pts は上面の高さの面に直した輪郭の点。fixed_yaw なら向きは yaw のまま動かさず、位置だけ直す。
    -> (中心, yaw, 重なり (IoU))"""
    pts = np.asarray(pts, np.float64)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    scale = 1000.0                                                 # mm で計算する (float32 の丸め対策)
    observed = cv2.convexHull((pts * scale).astype(np.float32)).reshape(-1, 2)
    eye_mm = np.asarray(eye, np.float64) * scale
    size_mm = [v * scale for v in size]

    # 色のにじみで実測輪郭が広がると、複数の角度でモデル全体が内側に
    # 入ってしまう。姿勢探索中だけ面積差を補正し、最後は元の輪郭で評価する。
    area = max(cv2.contourArea(observed), 1e-9)
    origin = observed.mean(axis=0)

    def score(x, y, a, normalize=True):
        model = silhouette_on_plane((x, y), a, size_mm, eye_mm, table_z * scale)
        if fixed_yaw or not normalize:
            return _iou(model, observed)
        ratio = math.sqrt(cv2.contourArea(model) / area)
        return _iou(model, origin + (observed-origin)*max(.90, min(1.10, ratio)))

    starts = [yaw]
    if not fixed_yaw and abs(size[0] - size[1]) < 0.25 * max(size[0], size[1]):     # 正方形に近いと向きを 90° 取り違えやすい
        starts.append(yaw + math.pi / 2.0)
    best = None
    for a0 in starts:
        x, y, a = center[0] * scale, center[1] * scale, a0
        s = score(x, y, a)
        step, astep = 4.0, math.radians(4.0)
        while step > 0.2:
            improved = False
            moves = [(step, 0, 0), (-step, 0, 0), (0, step, 0), (0, -step, 0)]
            if not fixed_yaw:
                moves += [(0, 0, astep), (0, 0, -astep)]
            for dx, dy, da in moves:
                v = score(x + dx, y + dy, a + da)
                if v > s + 1e-9:
                    x, y, a, s, improved = x + dx, y + dy, a + da, v, True
            if not improved:
                step, astep = step / 2.0, astep / 2.0
        if best is None or s > best[2]:
            best = (np.array([x, y]) / scale, a, s)
    c, a, s = best
    s = score(c[0]*scale, c[1]*scale, a, normalize=False)
    if fixed_yaw:
        return c, a, s
    if abs(size[0] - size[1]) < 1e-9:
        a = (a + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0  # 正方形は 90° ごとに同じ
    else:
        a = (a + math.pi / 2.0) % math.pi - math.pi / 2.0
    return c, a, s


# ---------- 検出 ----------

class ColorBoxDetector:
    def __init__(self, config: ColorConfig):
        self.config = config

    def mask(self, bgr, spec: ColorSpec):
        c = self.config
        img = cv2.GaussianBlur(bgr, (c.blur, c.blur), 0) if c.blur >= 3 else bgr
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in spec.hsv:
            m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        if c.morph >= 2:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (c.morph, c.morph)))
        if c.close >= 2:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (c.close, c.close)))
        return m

    def detect(self, bgr, K, D, T_base_cam, table_z=0.0):
        """-> (found, rejected)
        found:    [(key, BoxSpec, position[3], quaternion[x,y,z,w], 輪郭 (N, 2))]
        rejected: [(色の名前, 理由, 輪郭)]  (デバッグ表示用)"""
        h_img, w_img = bgr.shape[:2]
        cam_xy = T_base_cam[:2, 3]
        found, rejected = [], []
        for spec in self.config.colors:
            m = self.mask(bgr, spec)
            res = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            contours = res[0] if len(res) == 2 else res[1]       # OpenCV 3 / 4 の違い
            contours = sorted((c for c in contours if cv2.contourArea(c) >= self.config.min_area_px),
                              key=cv2.contourArea, reverse=True)
            n = 0
            for contour in contours:
                if n >= spec.max_count:
                    break
                pts = contour.reshape(-1, 2).astype(np.float64)
                if self.config.skip_border:
                    x, y, w, h = cv2.boundingRect(contour)
                    if x <= 1 or y <= 1 or x + w >= w_img - 1 or y + h >= h_img - 1:
                        rejected.append((spec.name, '画像の端にかかっている', pts))
                        continue
                pose = self.locate(spec.box, pts, K, D, T_base_cam, table_z)
                if isinstance(pose, str):
                    rejected.append((spec.name, pose, pts))
                    continue
                n += 1
                box = spec.box if n == 1 else BoxSpec(id=f'{spec.box.id}_{n}', size=spec.box.size, color=spec.name,
                                                      label=f'{spec.box.label} {n}' if spec.box.label else '')
                found.append((box.id, box, pose[0], pose[1], pts))
        return found, rejected

    def locate(self, box, pts, K, D, T_base_cam, table_z):
        """輪郭 (画素, (N, 2)) を机の上の箱に当てはめる。-> (position, quaternion)。箱とみなせなければ理由 (str)"""
        sx, sy, sz = box.size
        top = pixels_to_plane(pts, K, D, T_base_cam, table_z + sz)
        fit = fit_box_on_plane(top, (sx, sy), T_base_cam[:2, 3])
        if fit is None:
            return '机の面に写せない'
        center, yaw, extents = fit
        tol = self.config.size_tolerance
        # 小さすぎる (一部しか見えていない / 別の物) か、側面のはみ出しを考えても大きすぎる
        big = max(sx, sy) + 2.0 * sz
        if min(extents) < min(sx, sy) * (1.0 - tol) or max(extents) > big * (1.0 + tol):
            return f'大きさが合わない ({extents[0]*100:.1f} x {extents[1]*100:.1f} cm)'
        fixed = self.config.fixed_yaw is not None
        if fixed:      # 向きは決め打ち。位置は輪郭の重心から始めて重なりで直す
            yaw = self.config.fixed_yaw
        center, yaw, iou = refine_box(top, center, yaw, box.size, T_base_cam[:3, 3], table_z, fixed_yaw=fixed)
        if iou < self.config.min_overlap:
            return f'箱の形に合わない (重なり {iou:.2f})'
        pos = np.array([center[0], center[1], table_z + sz / 2.0])
        return pos, np.array([0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])


# ---------- 基準マーカーからカメラの位置 ----------

@dataclass
class ReferenceMarker:
    id: int = 49
    size: float = 0.08                        # 黒い枠の一辺 [m]
    position: tuple = (0.30, -0.25, 0.0)      # マーカー中心 (link_base) [m]
    yaw: float = 0.0                          # link_base の x 軸から見たマーカーの右方向 [rad]

    def T_base_marker(self):
        return make_T(rot_z(self.yaw), self.position)


class ReferenceCamera:
    """基準マーカーが見えるたびに T_base_cam を更新する。見えないときは最後の値を使い続ける
    (カメラは固定されている前提。箱やロボットの腕で一時的に隠れても止まらない)。"""

    def __init__(self, ref: ReferenceMarker, alpha=0.3, jump=0.05):
        self.ref, self.alpha, self.jump = ref, alpha, jump
        self.T_base_cam = None

    def update(self, corners, K, D=None):
        cands = [self.ref.T_base_marker() @ np.linalg.inv(T)
                 for T in marker_pose_candidates(corners, self.ref.size, K, D)]
        # カメラが机より下に来る解は捨てる
        cands = [T for T in cands if T[2, 3] > self.ref.position[2]]
        if not cands:
            return self.T_base_cam
        prev = self.T_base_cam
        if prev is None:
            self.T_base_cam = cands[0]
            return self.T_base_cam
        T = min(cands, key=lambda m: np.linalg.norm(m[:3, 3] - prev[:3, 3]))
        if np.linalg.norm(T[:3, 3] - prev[:3, 3]) > self.jump:      # カメラ (か基準マーカー) を動かした
            self.T_base_cam = cands[0]
            return self.T_base_cam
        q0, q1 = quat_from_matrix(prev[:3, :3]), quat_from_matrix(T[:3, :3])
        if np.dot(q0, q1) < 0.0:
            q1 = -q1
        q = q0 + self.alpha * (q1 - q0)
        self.T_base_cam = make_T(matrix_from_quat(q / np.linalg.norm(q)),
                                 prev[:3, 3] + self.alpha * (T[:3, 3] - prev[:3, 3]))
        return self.T_base_cam


def approx_camera_matrix(width, height, hfov_deg):
    """キャリブレーションが無いときの概算の内部パラメータ (水平画角から)。"""
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return np.array([[f, 0.0, width / 2.0], [0.0, f, height / 2.0], [0.0, 0.0, 1.0]])
