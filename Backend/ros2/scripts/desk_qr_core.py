"""机に貼った QR コード A・B からカメラの位置 (link_base <- カメラ) を求める (ROS に依存しない)。

前提: desk_calib.py で、QR A・B の中心が link_base のどこにあるかを実機で測ってある (config/desk_calib.yaml)。

求め方:
  1. A と B が両方写っている画像から、QR の「黒い部分の一辺」と「向き」を逆算する (配置)。
     A-B の距離が分かっているので、QR の大きさを定規で測らなくてよい。何枚か集めて中央値を取り、
     desk_calib.yaml の qr: に保存する (次からは片方しか写っていなくても使える)
  2. 配置が分かったら、写っている QR の 4 隅 (両方写っていれば 8 点) と机の上の位置を対応させて
     カメラの位置を解く (PnP)。A と B を一緒に使うので、1 枚だけのときより傾きが安定する
  3. どちらも隠れたら最後の値を使い続ける (カメラは固定の前提)
"""
import math
import os

import cv2
import numpy as np
import yaml

from aruco_boxes_core import make_T, marker_pose_candidates, matrix_from_quat, quat_from_matrix

UNIT = np.array([[-0.5, 0.5], [0.5, 0.5], [0.5, -0.5], [-0.5, -0.5]])     # 左上, 右上, 右下, 左下 (x 右, y 上)


def load_desk_calib(path):
    """desk_calib.yaml -> {'A': (x, y), 'B': (x, y), 'table_z': z, 'qr': {'A': (一辺, 向き rad), ...} か {}}"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    points, desk = data.get('points') or {}, data.get('desk') or {}
    if 'A' not in points or 'B' not in points:
        raise ValueError(f'{path}: QR A・B の位置がまだ無い (desk_calib.py record A / record B / solve)')
    out = {name: tuple(float(v) for v in points[name]['position'][:2]) for name in ('A', 'B')}
    out['table_z'] = float(desk.get('table_z', 0.0))
    out['qr'] = {name: (float(q['size']), math.radians(float(q['yaw_deg'])))
                 for name, q in (data.get('qr') or {}).items() if name in ('A', 'B')}
    return out


def save_qr_layout(path, layout):
    """配置 {'A': (一辺, 向き rad), 'B': ...} を desk_calib.yaml の qr: に書く (ほかの内容は残す)。"""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    data = yaml.safe_load(text) or {}
    data['qr'] = {name: {'size': round(float(s), 4), 'yaw_deg': round(math.degrees(y), 2)}
                  for name, (s, y) in sorted(layout.items())}
    header = ''.join(line + '\n' for line in text.splitlines() if line.startswith('#'))
    header += '' if 'qr:' in header else ('# qr:     カメラの画像から逆算した QR の黒い部分の一辺 [m] と向き (color_boxes.py が書く。'
                                          '消せば測り直す)\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(header)
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)


def qr_corners_on_desk(center, size, yaw, table_z):
    """机の上の QR の 4 隅 (link_base)。yaw は QR を正しい向きで見たときの右方向 (+x から反時計回り)。"""
    c, s = math.cos(yaw), math.sin(yaw)
    xy = UNIT * size @ np.array([[c, s], [-s, c]]) + np.asarray(center, dtype=np.float64)
    return np.column_stack([xy, np.full(4, table_z)])


def estimate_layout(corners_a, corners_b, pos_a, pos_b, K, D=None):
    """A・B が両方写った 1 枚から -> ({'A': (一辺, 向き), 'B': (一辺, 向き)}, 2 枚の面の向きのずれ [rad])。"""
    pos_a, pos_b = np.asarray(pos_a, dtype=np.float64), np.asarray(pos_b, dtype=np.float64)
    dist = float(np.linalg.norm(pos_b - pos_a))
    yaw_ab = math.atan2(pos_b[1] - pos_a[1], pos_b[0] - pos_a[0])
    best = None
    # 一辺 1 として解く (並進は一辺に比例する)。傾きが逆の解があるので、2 枚の面の向きがいちばん揃う組を使う
    for TA in marker_pose_candidates(corners_a, 1.0, K, D):
        for TB in marker_pose_candidates(corners_b, 1.0, K, D):
            agree = float(TA[:3, 2] @ TB[:3, 2])
            if best is None or agree > best[0]:
                best = (agree, TA, TB)
    if best is None:
        return None, None
    agree, TA, TB = best
    n = TA[:3, 2] + TB[:3, 2]
    n /= np.linalg.norm(n)                                   # 机の法線 (カメラ座標)
    ratio = float(n @ TA[:3, 3]) / float(n @ TB[:3, 3])      # 同じ平面に載るなら 一辺B / 一辺A
    if not (0.3 < ratio < 3.0):
        return None, None
    size_a = dist / float(np.linalg.norm(TA[:3, 3] - ratio * TB[:3, 3]))
    size_b = ratio * size_a
    ab = size_b * TB[:3, 3] - size_a * TA[:3, 3]
    ab /= np.linalg.norm(ab)
    layout = {}
    for name, T, size in (('A', TA, size_a), ('B', TB, size_b)):
        right = T[:3, 0]
        layout[name] = (size, yaw_ab + math.atan2(float(np.cross(ab, right) @ n), float(ab @ right)))
    return layout, math.acos(max(-1.0, min(1.0, agree)))


def _mean_angle(values):
    return math.atan2(float(np.median(np.sin(values))), float(np.median(np.cos(values))))


class DeskQrCamera:
    """QR A・B が写るたびに T_base_cam を更新する (color_boxes_core.ReferenceCamera の QR 2 枚版)。"""

    def __init__(self, calib, alpha=0.3, jump=0.05, layout_frames=8, text_a='A', text_b='B'):
        self.pos = {'A': calib['A'], 'B': calib['B']}
        self.table_z = calib['table_z']
        self.layout = dict(calib.get('qr') or {})            # {'A': (一辺, 向き)}。空なら画像から逆算する
        self.layout_from_file = len(self.layout) == 2
        self.texts = {text_a: 'A', text_b: 'B'}
        self.alpha, self.jump, self.layout_frames = alpha, jump, layout_frames
        self.T_base_cam = None
        self.visible = []             # 最後の画像で写っていた QR の名前
        self.corners = {}             # 最後の画像での 4 隅
        self.error_px = None          # 最後に解いたときの再投影誤差 [px]
        self.new_layout = False       # 配置がいま決まった (呼び出し側が保存して False に戻す)
        self._samples = []

    @property
    def ready(self):
        return len(self.layout) == 2

    def update(self, qrs, K, D=None):
        """qrs = [(中身, 4 隅)] (QrReader.read の結果) -> T_base_cam (まだ分からなければ None)"""
        seen = {}
        for text, corners in qrs:
            name = self.texts.get(text.strip())
            if name and name not in seen:
                seen[name] = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        self.visible, self.corners = sorted(seen), seen
        if not self.ready:
            if len(seen) == 2:
                layout, _ = estimate_layout(seen['A'], seen['B'], self.pos['A'], self.pos['B'], K, D)
                if layout is not None:
                    self._samples.append(layout)
            if len(self._samples) < self.layout_frames:
                return self.T_base_cam
            self.layout = {name: (float(np.median([s[name][0] for s in self._samples])),
                                  _mean_angle([s[name][1] for s in self._samples])) for name in ('A', 'B')}
            self.new_layout = True
        if not seen:
            return self.T_base_cam
        obj = np.vstack([qr_corners_on_desk(self.pos[n], *self.layout[n], self.table_z) for n in self.visible])
        img = np.vstack([seen[n] for n in self.visible])
        cands = self._solve(obj, img, K, D)
        if not cands:
            return self.T_base_cam
        prev = self.T_base_cam
        if prev is not None:
            cands.sort(key=lambda c: np.linalg.norm(c[0][:3, 3] - prev[:3, 3]))
        T, err = cands[0]
        if prev is None or np.linalg.norm(T[:3, 3] - prev[:3, 3]) > self.jump:
            if len(seen) < 2 and prev is not None:
                return prev          # 1 枚だけで大きく飛ぶ解は信用しない (傾きが逆の解)
            self.T_base_cam, self.error_px = T, err
            return T
        # 1 枚だけのときは傾きが不安定なので、ゆっくり混ぜる
        alpha = self.alpha if len(seen) == 2 else self.alpha * 0.2
        q0, q1 = quat_from_matrix(prev[:3, :3]), quat_from_matrix(T[:3, :3])
        if np.dot(q0, q1) < 0.0:
            q1 = -q1
        q = q0 + alpha * (q1 - q0)
        self.T_base_cam = make_T(matrix_from_quat(q / np.linalg.norm(q)), prev[:3, 3] + alpha * (T[:3, 3] - prev[:3, 3]))
        self.error_px = err
        return self.T_base_cam

    def _solve(self, obj, img, K, D):
        """-> [(T_base_cam, 再投影誤差 px)] (誤差の小さい順。カメラが机より下の解は除く)"""
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64)
        try:
            n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img.reshape(-1, 1, 2), K, D, flags=cv2.SOLVEPNP_IPPE)
        except cv2.error:
            return []
        out = []
        for rvec, tvec in zip(rvecs[:n], tvecs[:n]):
            if len(obj) > 4:
                rvec, tvec = cv2.solvePnPRefineLM(obj, img.reshape(-1, 1, 2), K, D, rvec, tvec)
            R, _ = cv2.Rodrigues(rvec)
            T = np.linalg.inv(make_T(R, np.asarray(tvec).reshape(3)))
            if T[2, 3] <= self.table_z:
                continue
            proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
            out.append((T, float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))))
        out.sort(key=lambda c: c[1])
        return out


def default_calib_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'desk_calib.yaml')
