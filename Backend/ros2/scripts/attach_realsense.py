"""WSL で ROS 起動中、Windows に共有済みの D435 を再接続する。"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

USBIPD = shutil.which('usbipd.exe') or '/mnt/c/Program Files/usbipd-win/usbipd.exe'


def attach(devices, run=subprocess.run):
    cameras = [d for d in devices if d.get('BusId') and
               (d.get('InstanceId') or '').upper().startswith('USB\\VID_8086&PID_0B07\\')]
    if not cameras:
        return 'Windows で D435 の USB 接続を待っています'
    if len(cameras) > 1:
        return 'D435 が複数あります。使用するカメラを手動で接続してください'
    camera = cameras[0]
    if camera.get('ClientIPAddress'):
        return 'D435 は既に USB/IP 接続中です'
    bus = camera['BusId']
    if not camera.get('PersistedGuid'):
        return f'初回のみ管理者 PowerShell で usbipd bind --busid {bus} を実行してください'
    # BUSID は抜き差しで変わるため、接続時も VID:PID で機種を限定する。
    result = run([USBIPD, 'attach', '--wsl', '--hardware-id', '8086:0b07'],
                 capture_output=True, timeout=15)
    if result.returncode:
        return '接続を再試行します ' + result.stderr.decode(errors='replace').strip()
    return 'D435 を WSL に接続しました'


def watch(parent):
    if not Path(USBIPD).is_file():
        print('[RealSense] usbipd.exe がありません。Windows で winget install usbipd を実行してください')
        return
    # 同じ PID が再利用されても元の起動コマンドだけを追跡する。
    process = Path(f'/proc/{parent}')
    try:
        original = process.stat()
    except FileNotFoundError:
        return
    previous = None
    while process.exists() and process.stat().st_ino == original.st_ino:
        try:
            state = subprocess.check_output([USBIPD, 'state'], stderr=subprocess.PIPE, timeout=8)
            message = attach(json.loads(state)['Devices'])
        except (OSError, subprocess.SubprocessError, ValueError, KeyError) as exc:
            message = f'USB 状態の取得または接続に失敗しました。再試行します ({exc})'
        if message != previous:
            print('[RealSense]', message, flush=True)
            previous = message
        time.sleep(4)


if __name__ == '__main__':
    watch(int(sys.argv[1]) if len(sys.argv) > 1 else os.getppid())
