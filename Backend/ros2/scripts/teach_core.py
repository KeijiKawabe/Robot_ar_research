"""教示 (ティーチング) した姿勢の保存形式と、再生用の軌道計算。ROS を使わない部分だけ。

teach_record.py (スペースで今の姿勢を保存) と teach_play.py (保存した姿勢を順に再生) が使う。
テスト: python3 tests/test_teach_core.py

記録ファイル (YAML。手で書き換えてよい):
  name: pick_small_box
  created: '2026-12-13T10:00:00'
  base_frame: link_base
  tcp_link: link_tcp
  waypoints:
  - name: p1                   # 自由に付け替えてよい (teach_play.py --steps grasp-lift のように使える)
    joints: {joint1: 0.0, ..., joint7: 0.0}     # [rad] 再生はこの値を使う
    gripper: 0.0               # drive_joint [rad] 0 = 全開, 0.85 = 全閉
    gripper_width: 0.085       # 指の開き [m] (gripper からの線形近似、参考値)
    ee:                        # link_base から見た link_tcp の姿勢 (参考値。TF が無いときは null)
      position: [x, y, z]
      orientation: [x, y, z, w]
    wait: 0.0                  # この姿勢に着いてから待つ時間 [s]
"""
import datetime
import json
import math
import os
import tempfile

ARM_JOINTS = [f'joint{i}' for i in range(1, 8)]
GRIPPER_JOINT = 'drive_joint'
GRIPPER_CLOSED = 0.85        # drive_joint [rad]: 0 = 全開, 0.85 = 全閉
GRIPPER_MAX_WIDTH = 0.085    # 全開のときの指の開き [m]


def gripper_width(joint):
    """drive_joint [rad] -> 指の開き [m] (pick_place.py の gripper_joint_for_width の逆)"""
    return max(0.0, GRIPPER_MAX_WIDTH * (1.0 - float(joint) / GRIPPER_CLOSED))


def clamp_gripper(joint):
    return min(GRIPPER_CLOSED, max(0.0, float(joint)))


# ---- 記録ファイル -----------------------------------------------------------
def new_recording(name, base_frame='link_base', tcp_link='link_tcp'):
    return {'name': name, 'created': datetime.datetime.now().isoformat(timespec='seconds'),
            'base_frame': base_frame, 'tcp_link': tcp_link, 'waypoints': []}


def make_waypoint(name, joints, gripper, ee=None, wait=0.0):
    """joints: {joint 名: rad} (ARM_JOINTS が全部入っていること), ee: (position, orientation) か None"""
    missing = [j for j in ARM_JOINTS if j not in joints]
    if missing:
        raise ValueError(f'関節角が足りない: {missing}')
    wp = {'name': str(name),
          'joints': {j: round(float(joints[j]), 5) for j in ARM_JOINTS},
          'gripper': round(clamp_gripper(gripper), 4),
          'gripper_width': round(gripper_width(clamp_gripper(gripper)), 4),
          'ee': None,
          'wait': float(wait)}
    if ee is not None:
        pos, quat = ee
        wp['ee'] = {'position': [round(float(v), 4) for v in pos],
                    'orientation': [round(float(v), 4) for v in quat]}
    return wp


def next_waypoint_name(recording):
    used = {wp['name'] for wp in recording['waypoints']}
    i = len(recording['waypoints']) + 1
    while f'p{i}' in used:
        i += 1
    return f'p{i}'


def _dump(recording, path):
    if path.endswith('.json'):
        return json.dumps(recording, ensure_ascii=False, indent=2)
    import yaml
    return yaml.safe_dump(recording, allow_unicode=True, sort_keys=False, default_flow_style=None)


def save_recording(recording, path):
    """途中で落ちても壊れないよう、一時ファイルに書いてから置き換える"""
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path), prefix='.tmp_', suffix=os.path.basename(path))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(_dump(recording, path))
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


def load_recording(path):
    with open(path, encoding='utf-8') as f:
        if path.endswith('.json'):
            rec = json.load(f)
        else:
            import yaml
            rec = yaml.safe_load(f)
    if not isinstance(rec, dict) or not isinstance(rec.get('waypoints'), list):
        raise ValueError(f'{path}: waypoints の一覧が無い')
    for i, wp in enumerate(rec['waypoints']):
        where = f'{path}: waypoints[{i}]'
        if not isinstance(wp, dict):
            raise ValueError(f'{where} が辞書ではない')
        wp.setdefault('name', f'p{i + 1}')
        joints = wp.get('joints') or {}
        missing = [j for j in ARM_JOINTS if j not in joints]
        if missing:
            raise ValueError(f'{where} ({wp["name"]}): 関節角が足りない {missing}')
        wp['joints'] = {j: float(joints[j]) for j in ARM_JOINTS}
        wp['gripper'] = clamp_gripper(wp.get('gripper', 0.0))
        wp['wait'] = float(wp.get('wait') or 0.0)
    rec.setdefault('name', os.path.splitext(os.path.basename(path))[0])
    return rec


def recording_path(name_or_path, directory):
    """'pick_small_box' -> <directory>/pick_small_box.yaml。パスや拡張子付きならそのまま"""
    if os.sep in name_or_path or name_or_path.endswith(('.yaml', '.yml', '.json')):
        return name_or_path
    return os.path.join(directory, name_or_path + '.yaml')


def select_steps(waypoints, spec):
    """'2-4' や '1,3,grasp' や 'approach-lift' (名前でも番号でもよい、番号は 1 始まり) -> waypoints の部分列"""
    if not spec:
        return list(waypoints)
    names = [wp['name'] for wp in waypoints]

    def index(token):
        token = token.strip()
        if token in names:
            return names.index(token)
        if token.isdigit() and 1 <= int(token) <= len(waypoints):
            return int(token) - 1
        raise ValueError(f'"{token}" という姿勢は無い (1〜{len(waypoints)} か {names})')

    out = []
    for part in spec.split(','):
        if '-' in part and part.strip() not in names:
            a, b = part.split('-', 1)
            i, j = index(a), index(b)
            out += waypoints[i:j + 1] if i <= j else waypoints[j:i + 1][::-1]
        else:
            out.append(waypoints[index(part)])
    return out


# ---- 軌道 ----------------------------------------------------------------
# 最小躍度 (5 次多項式) で 0 -> 1。始点と終点で速度・加速度 0。
def _s(t):
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t))


def _ds(t):
    return 30.0 * t * t * (1.0 - t) ** 2


def _dds(t):
    return 60.0 * t * (1.0 - t) * (1.0 - 2.0 * t)


def segment_duration(start, goal, max_vel, max_acc, min_time=0.2):
    """start -> goal (同じ長さの関節角の列) を max_vel [rad/s], max_acc [rad/s^2] 以内で動く時間 [s]"""
    d = max((abs(g - s) for s, g in zip(start, goal)), default=0.0)
    if d < 1e-6:
        return 0.0
    # 最小躍度の最大速度 = 1.875 d / T、最大加速度 = 5.774 d / T^2
    return max(min_time, 1.875 * d / max_vel, math.sqrt(5.774 * d / max_acc))


def segment_points(start, goal, duration, dt=0.05):
    """-> [(t, positions, velocities, accelerations)]。t = 0 は start、最後は goal で止まる"""
    start, goal = [float(v) for v in start], [float(v) for v in goal]
    if duration <= 0.0:
        return [(0.0, goal, [0.0] * len(goal), [0.0] * len(goal))]
    n = max(1, int(math.ceil(duration / dt)))
    out = []
    for k in range(n + 1):
        t = duration * k / n
        u = t / duration
        out.append((t,
                    [s + (g - s) * _s(u) for s, g in zip(start, goal)],
                    [(g - s) * _ds(u) / duration for s, g in zip(start, goal)],
                    [(g - s) * _dds(u) / duration ** 2 for s, g in zip(start, goal)]))
    return out
