import argparse
import os

import uvicorn


def main():
    p = argparse.ArgumentParser(description='Robot AR debug server (FastAPI + WebSocket)')
    p.add_argument('--host', default=os.environ.get('SERVER_HOST', '0.0.0.0'))
    p.add_argument('--port', type=int, default=int(os.environ.get('SERVER_PORT', '8000')))
    p.add_argument('--bridge', choices=['auto', 'ros', 'mock'],
                   default=os.environ.get('BRIDGE', 'auto'),
                   help='ros: rclpy を使う / mock: ROS なしのダミー / auto: rclpy があれば ros')
    args = p.parse_args()
    os.environ['BRIDGE'] = args.bridge
    uvicorn.run('app.main:app', host=args.host, port=args.port, log_level='info')


if __name__ == '__main__':
    main()
