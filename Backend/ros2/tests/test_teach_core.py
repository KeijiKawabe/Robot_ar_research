#!/usr/bin/env python3
"""teach_core.py のテスト。ROS は要らない (PyYAML だけ)。

  python3 tests/test_teach_core.py
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from teach_core import (ARM_JOINTS, GRIPPER_CLOSED, GRIPPER_MAX_WIDTH, gripper_width,  # noqa: E402
                        load_recording, make_waypoint, new_recording, next_waypoint_name, recording_path,
                        save_recording, segment_duration, segment_points, select_steps)


def joints(v):
    return {j: v + i * 0.1 for i, j in enumerate(ARM_JOINTS)}


def test_gripper_width():
    assert abs(gripper_width(0.0) - GRIPPER_MAX_WIDTH) < 1e-9
    assert gripper_width(GRIPPER_CLOSED) == 0.0
    assert gripper_width(2.0) == 0.0


def test_waypoint_and_roundtrip():
    rec = new_recording('t')
    for k in range(3):
        rec['waypoints'].append(make_waypoint(next_waypoint_name(rec), joints(k * 0.2), 0.4,
                                              ((0.3, 0.0, 0.1), (1.0, 0.0, 0.0, 0.0))))
    rec['waypoints'][1]['name'] = 'grasp'
    rec['waypoints'][2]['wait'] = 0.5
    rec['waypoints'].append(make_waypoint(next_waypoint_name(rec), joints(1.0), 9.0))   # ee なし, 範囲外
    assert [w['name'] for w in rec['waypoints']] == ['p1', 'grasp', 'p3', 'p4']
    assert rec['waypoints'][3]['gripper'] == GRIPPER_CLOSED and rec['waypoints'][3]['ee'] is None
    for ext in ('.yaml', '.json'):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sub', 'rec' + ext)
            save_recording(rec, path)
            assert os.listdir(os.path.dirname(path)) == ['rec' + ext]    # 一時ファイルが残らない
            back = load_recording(path)
            assert [w['name'] for w in back['waypoints']] == ['p1', 'grasp', 'p3', 'p4']
            assert abs(back['waypoints'][2]['joints']['joint3'] - 0.6) < 1e-6
            assert back['waypoints'][2]['wait'] == 0.5
            assert back['waypoints'][0]['ee']['orientation'] == [1.0, 0.0, 0.0, 0.0]


def test_make_waypoint_needs_all_joints():
    try:
        make_waypoint('x', {'joint1': 0.0}, 0.0)
    except ValueError:
        return
    raise AssertionError('関節が足りないのに通った')


def test_load_rejects_missing_joints():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'bad.yaml')
        with open(path, 'w') as f:
            f.write('waypoints:\n- name: a\n  joints: {joint1: 0.0}\n')
        try:
            load_recording(path)
        except ValueError as e:
            assert 'joint2' in str(e)
            return
    raise AssertionError('壊れた記録が読めてしまった')


def test_recording_path():
    assert recording_path('pick', '/r') == '/r/pick.yaml'
    assert recording_path('a/b.yaml', '/r') == 'a/b.yaml'
    assert recording_path('x.json', '/r') == 'x.json'


def test_select_steps():
    wps = [{'name': n} for n in ['p1', 'grasp', 'lift', 'p4']]
    names = lambda spec: [w['name'] for w in select_steps(wps, spec)]  # noqa: E731
    assert names(None) == ['p1', 'grasp', 'lift', 'p4']
    assert names('2-3') == ['grasp', 'lift']
    assert names('grasp-p4') == ['grasp', 'lift', 'p4']
    assert names('1,lift') == ['p1', 'lift']
    assert names('3-1') == ['lift', 'grasp', 'p1']
    for bad in ('5', 'nope', '0'):
        try:
            select_steps(wps, bad)
        except ValueError:
            continue
        raise AssertionError(f'{bad} が通った')


def test_segment_limits():
    start, goal = [0.0, 0.0, 0.5], [1.0, -0.5, 0.5]
    vmax, amax = 0.6, 1.0
    T = segment_duration(start, goal, vmax, amax)
    pts = segment_points(start, goal, T, dt=0.01)
    assert pts[0][0] == 0.0 and abs(pts[-1][0] - T) < 1e-9
    assert pts[0][1] == start and all(abs(a - b) < 1e-12 for a, b in zip(pts[-1][1], goal))
    assert all(abs(v) < 1e-12 for v in pts[0][2] + pts[-1][2])               # 止まって始まり止まって終わる
    assert max(abs(v) for p in pts for v in p[2]) <= vmax + 1e-6
    assert max(abs(a) for p in pts for a in p[3]) <= amax + 1e-3
    assert all(p[1][2] == 0.5 for p in pts)                                  # 動かない関節は動かない
    # 位置の差分と速度が合っている
    for (t0, p0, v0, _), (t1, p1, v1, _) in zip(pts, pts[1:]):
        assert abs((p1[0] - p0[0]) / (t1 - t0) - (v0[0] + v1[0]) / 2) < 1e-3


def test_segment_zero():
    assert segment_duration([0.1, 0.2], [0.1, 0.2], 1.0, 1.0) == 0.0
    assert len(segment_points([0.0], [0.0], 0.0)) == 1


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for t in tests:
        t()
        print(f'ok  {t.__name__}')
    print(f'{len(tests)} tests passed')
