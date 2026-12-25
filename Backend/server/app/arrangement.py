"""移動・相対配置・整列の計算。link_base の机上 (z=0)、ロボットの左から右。"""
import math
import time
from dataclasses import dataclass, replace

from .task_protocol import RADIAL, SCREEN

XY_TOL = 0.006
YAW_TOL = math.radians(5)
CLEARANCE = 0.01


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    yaw: float
    size: tuple

    def extent(self):
        c, s = abs(math.cos(self.yaw)), abs(math.sin(self.yaw))
        a, b, _ = self.size
        return (a*c + b*s)/2, (a*s + b*c)/2

    def overlaps(self, other):
        dx, dy = self.extent()
        ex, ey = other.extent()
        return (abs(self.x-other.x) < dx+ex+CLEARANCE and
                abs(self.y-other.y) < dy+ey+CLEARANCE)

    def matches(self, target):
        return (math.hypot(self.x-target.x, self.y-target.y) <= XY_TOL and
                abs(math.remainder(self.yaw-target.yaw, math.pi)) <= YAW_TOL)


def observe(scene, *, now=None):
    if now is None:
        now = time.time()
    if not scene.get("yaw_measured", True):
        raise ValueError("箱の向きが固定設定です。fixed_yaw_deg を null にしてください")
    if scene.get('frame_id') != 'link_base' or not 0 <= now-(scene.get('stamp') or 0) <= 2:
        raise ValueError('link_base の新しい観測が必要です')
    boxes = {}
    for obj in scene['objects']:
        key = obj['id']
        x, y, z = obj['position']
        a, b, h = obj['size']
        i, j, k, w = obj['orientation']
        if (not key or key in boxes or key.startswith('unity/') or not obj.get('observed', True)
                or not all(map(math.isfinite, (x,y,z,a,b,h,i,j,k,w)))
                or min(a,b,h) <= 0 or abs(z-h/2) > 0.012
                or abs(math.hypot(i,j,k,w)-1) > .01 or math.hypot(i,j) > .05):
            raise ValueError(f'{key} の机上の位置・姿勢を確認できません')
        boxes[key] = Box(x, y, 2*math.atan2(k,w), (a,b,h))
    return boxes


def plan(boxes, ids, gap):
    if not all(key in boxes for key in ids):
        raise ValueError('対象の箱を見失いました')
    selected = [boxes[key] for key in ids]
    x = (min(b.x for b in selected)+max(b.x for b in selected))/2
    center = (min(b.y - b.size[1]/2 for b in selected) +
              max(b.y + b.size[1]/2 for b in selected)) / 2
    edge = center + (sum(b.size[1] for b in selected)+gap*(len(ids)-1))/2
    targets = {}
    for key in ids:
        a, b, _ = boxes[key].size
        y = edge-b/2
        if x-a/2 < .20 or x+a/2 > .60 or abs(y)+b/2 > .30:
            raise ValueError('整列すると配置範囲を超えます')
        targets[key] = replace(boxes[key], x=x, y=y, yaw=0)
        edge -= b+gap
    return targets


def move_order(boxes, targets):
    """先に空けるべき場所を調べ、循環や障害物があれば動かす前に中断。"""
    simulated = boxes.copy()
    pending = [k for k,t in targets.items() if not boxes[k].matches(t)]
    order = []
    while pending:
        for key in pending:
            if not any(targets[key].overlaps(b) for k,b in simulated.items() if k != key):
                simulated[key] = targets[key]
                order.append(key)
                pending.remove(key)
                break
        else:
            raise ValueError('置き先が塞がっているため整列できません')
    return order


AXIS_VECTOR = {'near': (-1, 0), 'far': (1, 0), 'left': (0, 1), 'right': (0, -1)}


def screen_vector(source, direction, transform):
    """画像の行または列に沿う直線を、箱の中心を通る水平面と交差させる。"""
    try:
        matrix = [[float(v) for v in row] for row in transform]
        if (len(matrix) != 3 or any(len(row) != 4 for row in matrix)
                or not all(math.isfinite(v) for row in matrix for v in row)):
            raise ValueError
        right, down, forward, origin = zip(*matrix)
        cross = (right[1]*down[2] - right[2]*down[1],
                 right[2]*down[0] - right[0]*down[2],
                 right[0]*down[1] - right[1]*down[0])
        if (any(abs(math.hypot(*axis)-1) > .001 for axis in (right, down, forward))
                or math.dist(cross, forward) > .001):
            raise ValueError
        ray = (source.x-origin[0], source.y-origin[1], source.size[2]/2-origin[2])
        if ray[2] >= -.05 or sum(a*b for a,b in zip(ray, forward)) <= 0:
            raise ValueError
        axis = right if direction in ('screen_left', 'screen_right') else down
        sign = -1 if direction in ('screen_left', 'screen_up') else 1
        dx, dy = (sign*(axis[i] - axis[2]*ray[i]/ray[2]) for i in (0, 1))
        length = math.hypot(dx, dy)
        if length < .01:
            raise ValueError
        return dx/length, dy/length
    except (TypeError, ValueError, OverflowError):
        raise ValueError('カメラの向きを確認できません。上面図の方向で指定してください') from None


def move_target(boxes, cmd, camera=None):
    source = boxes[cmd.object_id]
    if cmd.direction == 'between':
        first, second = (boxes[key] for key in cmd.object_ids)
        target = replace(source, x=(first.x+second.x)/2, y=(first.y+second.y)/2)
    else:
        if cmd.direction in SCREEN:
            dx, dy = screen_vector(source, cmd.direction, camera)
        elif cmd.direction in RADIAL:
            ref = boxes[cmd.reference_id]
            x, y = ref.x-source.x, ref.y-source.y
            length = math.hypot(x, y)
            if length < .001 or (cmd.direction == 'toward' and cmd.distance_m >= length):
                raise ValueError('基準の箱に近すぎるか、通り越す指定です')
            scale = (1 if cmd.direction == 'toward' else -1)/length
            dx, dy = x*scale, y*scale
        else:
            dx, dy = AXIS_VECTOR[cmd.direction]
        target = replace(source, x=source.x + dx*cmd.distance_m, y=source.y + dy*cmd.distance_m)
    return checked_target(boxes, cmd.object_id, target)


def relative_target(boxes, cmd):
    source = boxes[cmd.object_id]
    ref = boxes[cmd.reference_id]
    dx, dy = AXIS_VECTOR[cmd.direction]
    a, b = source.extent()
    u, v = ref.extent()
    radii = a + u if dx else b + v
    distance = cmd.distance_m if cmd.distance_m is not None else radii + (cmd.spacing or .03)
    if distance < radii + .03 - 1e-9:
        raise ValueError('中心間距離が短すぎます。箱の端同士を3cm以上空けてください')
    target = replace(source, x=ref.x + dx * distance, y=ref.y + dy * distance)
    return checked_target(boxes, cmd.object_id, target)


def checked_target(boxes, object_id, target):
    source = boxes[object_id]
    a, b = target.extent()
    if not all(map(math.isfinite, (target.x, target.y))):
        raise ValueError('配置座標が不正です')
    if target.x - a < .20 or target.x + a > .60 or abs(target.y) + b > .30:
        raise ValueError('指定位置では箱が配置範囲を超えます')
    for key, other in boxes.items():
        if key != object_id and target.overlaps(other):
            raise ValueError(f'置き先が {key} に近すぎます')
    if source.matches(target):
        raise ValueError('すでに指定位置にあります')
    return target
