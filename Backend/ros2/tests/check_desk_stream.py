"""ROS 2 integration check. Run in an isolated ROS domain without a camera or robot."""
import json
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from aruco_boxes_core import objects_message
from color_boxes_core import ColorConfig
from desk_objects import DeskObjects


def check():
    with tempfile.NamedTemporaryFile(mode='w') as calib:
        # A -> B points along +Y of link_base.
        calib.write('points: {A: {position: [0.1, 0.2, 0]}, B: {position: [0.1, 0.5, 0]}}\n')
        calib.flush()
        rclpy.init(args=['--ros-args', '-p', f'desk_calib:={calib.name}'])
        node = DeskObjects()
        try:
            pub = node.create_publisher(String, '/unity/scene/objects', 10)
            received = []
            node.create_subscription(String, '/scene/objects',
                                     lambda msg: received.append(json.loads(msg.data)), 10)
            config = ColorConfig.from_dict({'colors': {'red': {
                'id': 'item_1', 'hsv': [[[0, 80, 40], [10, 255, 255]]]}}})
            spec = config.colors[0].box
            poses = {1: ([0.05, 0.5, 0.025], [0, 0, 0, 1])}
            for current in (poses, {}):
                payload = objects_message({1: spec}, current, 'link_base')
                deadline = time.monotonic() + 5
                received.clear()
                pub.publish(String(data=json.dumps(payload)))
                while not received and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert received, 'No /scene/objects message'
                scene = received[-1]
                assert scene['frame_id'] == 'desk'
                if current:
                    box, = scene['objects']
                    assert box['id'] == 'item_1' and box['color'] == 'red'
                    assert box['position'] == [0.3, 0.05, 0.025]
                    assert box['yaw_deg'] == -90
                else:
                    assert scene['objects'] == []
                print(scene)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    check()
