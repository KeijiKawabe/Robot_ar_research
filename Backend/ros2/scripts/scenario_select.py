#!/usr/bin/env python3
"""動いている GhostAR のシナリオを PC から切り替える (make scenario NAME=...)。名前なしなら一覧を出す。"""
import json
import sys
import time
import uuid

import rclpy
from std_msgs.msg import String

WAIT = 15  # 返事を待つ秒数


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else ''
    request = dict(id=uuid.uuid4().hex, name=name)
    replies = []

    def receive(msg):
        data = json.loads(msg.data)
        if data.get('id') == request['id']:
            replies.append(data)

    rclpy.init()
    node = rclpy.create_node('scenario_select')
    node.create_subscription(String, '/scenario/status', receive, 10)
    publisher = node.create_publisher(String, '/scenario/select', 10)
    end = time.monotonic() + WAIT
    send_at = 0.0
    while not replies and time.monotonic() < end:
        # 接続の途中では届かないことがある。同じ id で送り直しても、切り替わるのは 1 回だけ。
        if publisher.get_subscription_count() and time.monotonic() >= send_at:
            publisher.publish(String(data=json.dumps(request)))
            send_at = time.monotonic() + 1
        rclpy.spin_once(node, timeout_sec=0.1)
    found = publisher.get_subscription_count()
    node.destroy_node()
    rclpy.try_shutdown()
    if not replies:
        print('返事がありません。切り替わったかは make scenario で確認してください' if found
              else 'GhostAR が動いていません。make ghost で起動し、Simulation か Real を選んでください')
        return 1
    reply = replies[0]
    print(reply['message'])
    if not name:
        for item in reply['scenarios']:
            print(f'  {"*" if item["name"] == reply["current"] else " "} {item["name"]:<16} {item["label"]}')
    return 0 if reply['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
