"""発話の解釈契約と、表示方法に依存しないタスクイベント。"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field

VERSION = 1
HISTORY_MAX_TURNS = 6
AXES = ('near', 'far', 'left', 'right')
SCREEN = ('screen_up', 'screen_down', 'screen_left', 'screen_right')
RADIAL = ('toward', 'away')
ROUTES = ('near', 'far', 'left', 'right', 'up')  # 障害物のどちら側を通るか
EXECUTABLE = ('pick', 'release', 'arrange', 'move', 'reroute')
ACTIONS = (*EXECUTABLE, 'clarify', 'none')
QUESTIONS = ('ambiguous_object', 'missing_object', 'ambiguous_place', 'missing_place',
             'unclear')
REASONS = ('resolved', *QUESTIONS, 'unsupported', 'non_command')


@dataclass
class Command:
    action: str
    object_id: str | None = None
    place_id: str | None = None
    reply: str = ''
    meta: dict = field(default_factory=dict)
    reason: str = 'resolved'
    candidate_object_ids: list[str] = field(default_factory=list)
    candidate_place_ids: list[str] = field(default_factory=list)

    object_ids: list[str] = field(default_factory=list)
    spacing: float | None = None
    reference_id: str | None = None
    direction: str | None = None
    distance_m: float | None = None
    route: str | None = None

    def decision(self):
        return {key: getattr(self, key) for key in OUTPUT_SCHEMA['properties']}


OUTPUT_SCHEMA = {
    'type': 'object',
    'properties': {
        'action': {'type': 'string', 'enum': list(ACTIONS)},
        'object_id': {'anyOf': [{'type': 'string'}, {'type': 'null'}]},
        'place_id': {'anyOf': [{'type': 'string'}, {'type': 'null'}]},
        'object_ids': {'type': 'array', 'items': {'type': 'string'}},
        'reference_id': {'anyOf': [{'type': 'string'}, {'type': 'null'}]},
        'direction': {'enum': [*AXES, *SCREEN, *RADIAL, 'between', None]},
        'distance_m': {'anyOf': [{'type': 'number'}, {'type': 'null'}]},
        'spacing': {'anyOf': [{'type': 'number'}, {'type': 'null'}]},
        'route': {'enum': [*ROUTES, None]},
        'reply': {'type': 'string'},
        'reason': {'type': 'string', 'enum': list(REASONS)},
        'candidate_object_ids': {'type': 'array', 'items': {'type': 'string'}},
        'candidate_place_ids': {'type': 'array', 'items': {'type': 'string'}},
    },
    'additionalProperties': False,
}
OUTPUT_SCHEMA['required'] = list(OUTPUT_SCHEMA['properties'])


def invalid():
    return Command('none', reply='指令の形式を確認できませんでした。', reason='invalid_response',
                   meta={'error': True})


def candidates_used(cmd):
    return bool(cmd.candidate_object_ids or cmd.candidate_place_ids)


def validate(data: dict, scene: dict, place_targets: list) -> Command:
    """推論時の一覧だけに存在した ID も送信直前に再検査する。"""
    if not isinstance(data, dict) or data.keys() != OUTPUT_SCHEMA['properties'].keys():
        return invalid()
    cmd = Command(**data)
    if (cmd.action not in ACTIONS or cmd.reason not in REASONS or not isinstance(cmd.reply, str)
            or any(v is not None and (not isinstance(v, str) or not v)
                   for v in (cmd.object_id, cmd.place_id))):
        return invalid()
    objects = [o['id'] for o in scene.get('objects', [])]
    places = [str(t['id']) for t in place_targets]
    for candidates, known in ((cmd.candidate_object_ids, objects), (cmd.candidate_place_ids, places)):
        if (not isinstance(candidates, list)
                or any(not isinstance(i, str) or not i or known.count(i) != 1 for i in candidates)
                or len(set(candidates)) != len(candidates)):
            return invalid()
    if not isinstance(cmd.object_ids, list):
        return invalid()
    if cmd.action == 'reroute':
        # 運ぶ箱と置き場所はサーバーが覚えている。通り道だけを受け取る。
        if (cmd.route not in ROUTES or cmd.reason != 'resolved' or cmd.object_ids or candidates_used(cmd)
                or any(v is not None for v in (cmd.object_id, cmd.place_id, cmd.reference_id, cmd.direction,
                                               cmd.distance_m, cmd.spacing))):
            return invalid()
        return cmd
    if cmd.route is not None:
        return invalid()
    if cmd.action == 'move':
        if cmd.place_id or cmd.spacing is not None:
            return invalid()
        if cmd.direction == 'between':
            if (cmd.reference_id is not None or cmd.distance_m is not None or len(cmd.object_ids) != 2
                    or any(not isinstance(i, str) or not i or objects.count(i) != 1 for i in cmd.object_ids)
                    or len(set([cmd.object_id, *cmd.object_ids])) != 3):
                return invalid()
        else:
            if (cmd.object_ids or type(cmd.distance_m) not in (float, int)
                    or not .01 <= cmd.distance_m <= .30):
                return invalid()
            if cmd.direction in RADIAL:
                if (not isinstance(cmd.reference_id, str) or not cmd.reference_id
                        or cmd.reference_id == cmd.object_id or objects.count(cmd.reference_id) != 1):
                    return invalid()
            elif cmd.direction not in AXES + SCREEN or cmd.reference_id is not None:
                return invalid()
    elif any(v is not None for v in (cmd.reference_id, cmd.direction, cmd.distance_m)):
        if (cmd.action != 'pick' or cmd.place_id or cmd.object_ids
                or not isinstance(cmd.reference_id, str) or not cmd.reference_id
                or cmd.reference_id == cmd.object_id or objects.count(cmd.reference_id) != 1
                or cmd.direction not in ('near', 'far', 'left', 'right')):
            return invalid()
        if cmd.distance_m is not None:
            if cmd.spacing is not None or type(cmd.distance_m) not in (float, int) or not 0 < cmd.distance_m <= 1:
                return invalid()
        elif cmd.spacing is not None and (type(cmd.spacing) not in (float, int) or not .03 <= cmd.spacing <= .15):
            return invalid()
    elif cmd.action == 'arrange':
        if (cmd.object_id or cmd.place_id or len(cmd.object_ids) < 2
                or any(not isinstance(i, str) or not i or objects.count(i) != 1 for i in cmd.object_ids)
                or len(set(cmd.object_ids)) != len(cmd.object_ids)
                or type(cmd.spacing) not in (float, int) or not 0.03 <= cmd.spacing <= 0.15):
            return invalid()
    elif cmd.object_ids or cmd.spacing is not None:
        return invalid()
    if cmd.action == 'clarify':
        if ((cmd.object_id and cmd.candidate_object_ids) or (cmd.place_id and cmd.candidate_place_ids)
                or cmd.reason not in QUESTIONS):
            return invalid()
        if cmd.reason == 'ambiguous_object' and len(cmd.candidate_object_ids) < 2:
            return invalid()
        if cmd.reason == 'ambiguous_place' and len(cmd.candidate_place_ids) < 2:
            return invalid()
    elif cmd.candidate_object_ids or cmd.candidate_place_ids:
        return invalid()
    elif cmd.action == 'none':
        if cmd.reason not in ('unsupported', 'non_command') or cmd.object_id or cmd.place_id:
            return invalid()
    elif cmd.reason != 'resolved' or (cmd.action == 'release' and (cmd.object_id or cmd.place_id)):
        return invalid()
    if (cmd.action in ('pick', 'move') or cmd.object_id) and (not cmd.object_id or objects.count(cmd.object_id) != 1):
        return Command('clarify', reason='missing_object', reply='対象の箱を確認できません。どの箱ですか？')
    if cmd.place_id and places.count(cmd.place_id) != 1:
        return Command('clarify', object_id=cmd.object_id, reason='missing_place',
                       reply='置き場所を確認できません。どこに置きますか？')
    return cmd


def task_event(request_id, stage, state, **details):
    return {'type': 'task_event', 'schema_version': VERSION, 'request_id': request_id,
            'timestamp': time.time(), 'stage': stage, 'state': state, **details}


def _round(values, digits=3):
    return [round(float(v), digits) for v in values]


def build_context(text: str, scene: dict, place_targets: list, history: list | None) -> str:
    """LLM に渡すユーザーメッセージ (JSON) を作る。"""
    objects = []
    for o in scene.get('objects', []):
        item = {'id': o['id']}
        for key in ('label', 'color', 'description'):   # Unity 側が付けていれば渡す
            if o.get(key):
                item[key] = o[key]
        item['position_xyz'] = _round(o.get('position', []))
        item['size_xyz'] = _round(o.get('size', []))
        objects.append(item)
    targets = []
    for t in place_targets:
        item = {'id': str(t['id'])}
        if t.get('label'):
            item['label'] = t['label']
        if t.get('position'):
            item['position_xyz'] = _round(t['position'])
        targets.append(item)
    turns = [{'utterance': h.get('text', ''),
              'your_answer': {k: h.get(k) for k in OUTPUT_SCHEMA['properties']}}
             for h in (history or [])[-HISTORY_MAX_TURNS:]]
    return json.dumps({
        'schema_version': VERSION,
        'capabilities': {'actions': list(EXECUTABLE), 'max_actions': 1,
                         'destination': 'pick: registered_place_id or relative_to_object; move: offset or midpoint',
                         'move': {'axes': AXES, 'screen_axes': SCREEN, 'radial': RADIAL,
                                  'midpoint': 'between', 'distance_range_m': [.01, .30],
                                  'small_step_m': .03, 'view': scene.get('view', 'top'),
                                  'camera_calibrated': scene.get('camera_to_base') is not None},
                         'relative_to_object': {'directions': ['near', 'far', 'left', 'right'],
                                                'default_edge_gap_m': 0.03},
                         'reroute': {'routes': ROUTES, 'only_when': 'route_question is not null'},
                         'arrange': {'pattern': 'horizontal_line', 'spacing_m': [0.03, 0.15]}},
        'coordinates': {'frame_id': scene.get('frame_id') or 'link_base', 'unit': 'm'},
        'route_question': scene.get('route_question'),
        'objects': objects, 'place_targets': targets, 'history': turns,
        'utterance': text}, ensure_ascii=False)
