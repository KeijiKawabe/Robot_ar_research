"""Choose one controller before starting ROS. The selector then gives port 8000 to the app."""
import os
from pathlib import Path

import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel

app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
selected = None
robot_ip = os.environ.get('REAL_ROBOT_IP', '').strip()


class Selection(BaseModel):
    mode: str
    confirm_ip: str = ''


@app.get('/api/runtime')
async def runtime():
    return {'mode': selected, 'starting': True, 'robot_ip': robot_ip,
            'ghost': os.getenv('GHOST_PREVIEW') == 'true'}


@app.post('/api/runtime')
async def choose(body: Selection):
    global selected
    if selected:
        raise HTTPException(409, 'すでに起動中です。ページを再読み込みしてください。')
    if body.mode not in ('simulation', 'real'):
        raise HTTPException(400, '操作先を選んでください。')
    if body.mode == 'real' and (not robot_ip or body.confirm_ip != robot_ip):
        raise HTTPException(400, '実機の接続先を確認してください。')
    selected = body.mode
    web.should_exit = True
    return {'mode': selected}


@app.get('/{path:path}')
async def selector(path: str):
    return FileResponse(Path(__file__).parent / 'static' / 'launch.html',
                        headers={'Cache-Control': 'no-store', 'X-Frame-Options': 'DENY'})


web = uvicorn.Server(uvicorn.Config(app, host='0.0.0.0', port=8000))

if __name__ == '__main__':
    web.run()
    if selected:
        os.environ['ROBOT_IP'] = robot_ip if selected == 'real' else ''
        os.execlp('bash', 'bash', '/home/ros/scripts/sim_unity.sh')
