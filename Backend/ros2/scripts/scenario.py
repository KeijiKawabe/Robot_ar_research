"""シナリオ (障害物・漫符・質問文) の読み込みと、通り道の指示を経由点に直す計算。ROS は使わない。"""
import csv
import datetime
import math
import os
import re

ROUTES = {'near': '手前側', 'far': '奥側', 'left': '左側', 'right': '右側', 'up': '上'}
GRIPPER_RADIUS = 0.075  # 真下を向いたグリッパーの、中心から外側までの見込み [m]
GAPS = (0.03, 0.06, 0.015)  # 障害物との間隔の候補 [m]。前から順に試す
TRIGGERS = ('collision',)  # ghost_pick.py が判定できる出来事。新しい出来事は判定のコードと一緒に足す
NONE = 'none'  # シナリオなし
EMPTY = dict(name=NONE, label='シナリオなし', trigger='', pattern='', question='', obstacles=[])
DIRECTORY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'scenarios')
LOG = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'scenario_log.csv')


def names(directory=DIRECTORY):
    return [NONE] + sorted(f[:-5] for f in os.listdir(directory) if f.endswith('.yaml'))


def record(name, path=None):
    """切り替えた時刻 (日本時間) と名前を残す。実験データとの照合用"""
    path = path or LOG
    now = datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=9)))
    new = not os.path.exists(path)
    with open(path, 'a', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        if new:
            writer.writerow(['time', 'scenario'])
        writer.writerow([now.isoformat(timespec='milliseconds'), name])


def load(name, directory=DIRECTORY):
    """-> {'name', 'label', 'trigger', 'pattern', 'question', 'obstacles': [{'id', 'label', 'size', 'position', 'yaw'}]}"""
    import yaml

    if name == NONE:
        return EMPTY
    if not re.fullmatch(r'[a-z0-9_]+', name):
        raise ValueError(f'シナリオ名が不正です: {name!r}')
    if name not in names(directory):
        raise ValueError(f'シナリオ "{name}" はありません。使えるのは {", ".join(names(directory))} です')
    with open(os.path.join(directory, name + '.yaml'), encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if data.get('trigger') not in TRIGGERS:
        raise ValueError(f'{name}.yaml: trigger は {", ".join(TRIGGERS)} のどれかにしてください')
    if data.get('frame_id') != 'link_base':
        raise ValueError('障害物は link_base 基準で書いてください')
    obstacles = []
    for o in data.get('obstacles') or []:
        size, position = ([float(v) for v in o[k]] for k in ('size', 'position'))
        yaw = math.radians(float(o.get('yaw_deg', 0)))
        if (len(size) != 3 or len(position) != 3 or min(size) <= 0
                or not all(math.isfinite(v) for v in [*size, *position, yaw])):
            raise ValueError(f'障害物の形式が違います: {o}')
        obstacles.append(dict(id='obstacle/' + str(o['id']), label=str(o.get('label', '障害物')),
                              size=size, position=position, yaw=yaw))
    if data['trigger'] == 'collision' and not obstacles:
        raise ValueError(f'{name}.yaml: collision には障害物が必要です')
    return dict(name=name, label=str(data['label']), trigger=data['trigger'], pattern=str(data['pattern']), question=str(data['question']), obstacles=obstacles)


def half_extents(obstacle):
    """上から見た障害物を囲む、x・y 軸に沿った長方形の半分の長さ"""
    c, s = abs(math.cos(obstacle['yaw'])), abs(math.sin(obstacle['yaw']))
    sx, sy, _ = obstacle['size']
    return (c * sx + s * sy) / 2, (s * sx + c * sy) / 2


def waypoint(route, obstacle, load_radius, z, hang, gap):
    """通り道の指示 -> 手先が通る点 (link_base)。z は横を通るときの高さ、hang は手先より下に出る長さ。"""
    x, y, center_z = obstacle['position']
    hx, hy = half_extents(obstacle)
    clear = max(load_radius, GRIPPER_RADIUS) + gap
    if route == 'up':
        return [x, y, center_z + obstacle['size'][2] / 2 + hang + gap]
    dx, dy = {'near': (-1, 0), 'far': (1, 0), 'left': (0, 1), 'right': (0, -1)}[route]
    return [x + dx * (hx + clear), y + dy * (hy + clear), z]


def overlaps(obstacle, position, radius):
    """上から見て、position から radius 以内に障害物があるか"""
    dx, dy = (position[i] - obstacle['position'][i] for i in range(2))
    c, s = math.cos(obstacle['yaw']), math.sin(obstacle['yaw'])
    local = abs(c * dx + s * dy), abs(-s * dx + c * dy)
    return math.hypot(*(max(0.0, d - w / 2) for d, w in zip(local, obstacle['size']))) < radius


def interpolate(frames, step=0.02):
    """関節角の列を、1 関節あたり step [rad] 以下の間隔に細かくする。"""
    yield frames[0]
    for a, b in zip(frames, frames[1:]):
        n = max(1, math.ceil(max(abs(q - p) for p, q in zip(a['q'], b['q'])) / step))
        for i in range(1, n):
            u = i / n
            yield dict(t=a['t'] + (b['t'] - a['t']) * u, held=a['held'],
                       q=[p + (q - p) * u for p, q in zip(a['q'], b['q'])])
        yield b


def cut(frames, hit):
    """hit の時点で止まる再生用の列。最後の 1 枚は、ちょうど当たった姿勢"""
    return [f for f in frames if f['t'] < hit['t']] + [{k: hit[k] for k in ('t', 'q', 'held')}]
