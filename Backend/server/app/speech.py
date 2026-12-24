"""Quest の短い発話を文字起こしする独立サービス。ロボットへの指令は送らない。"""
import asyncio
import os
from contextlib import asynccontextmanager
from pathlib import Path
from time import perf_counter

import numpy as np
from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse

RATE = 16000
MAX_BYTES = RATE * 2 * 15


@asynccontextmanager
async def lifespan(app):
    from faster_whisper import WhisperModel

    app.state.model = WhisperModel(os.getenv("WHISPER_MODEL", "turbo"),
                                   device="cuda", compute_type="float16")
    app.state.lock = asyncio.Lock()
    yield


app = FastAPI(title="Quest Japanese transcription", lifespan=lifespan)


# ブラウザは MangAR の Docker コンテナを経由せず、PC 上の推論サービスに接続する。
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:8000", "http://127.0.0.1:8000"],
    allow_methods=["GET", "POST"],
    allow_headers=["Content-Type"],
)


@app.get("/health")
async def health():
    return {"ready": True}


def recognize(model, pcm):
    audio = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768
    start = perf_counter()
    segments, _ = model.transcribe(audio, language="ja", beam_size=1, vad_filter=True,
                                   condition_on_previous_text=False)
    text = "".join(segment.text for segment in segments).strip()
    return {"text": text, "elapsed_ms": round((perf_counter() - start) * 1000)}


@app.post("/transcribe")
async def transcribe(request: Request):
    """16 kHz / mono / signed PCM16 little-endian, 0.2–15 seconds."""
    if request.headers.get("content-type") != "application/octet-stream":
        raise HTTPException(415, "Expected application/octet-stream")
    pcm = bytearray()
    async for chunk in request.stream():
        if len(pcm) + len(chunk) > MAX_BYTES:
            raise HTTPException(413, "Recording too long")
        pcm.extend(chunk)
    if len(pcm) < RATE * 2 // 5 or len(pcm) % 2:
        raise HTTPException(400, "Invalid PCM length")
    if app.state.lock.locked():
        raise HTTPException(503, "Recognizer busy")
    async with app.state.lock:
        return await asyncio.to_thread(recognize, app.state.model, pcm)


@app.get("/static/{name}")
async def speech_page(name: str):
    """ROS を起動しない場合も同じテスト画面を使える。"""
    if name not in {"speech.html", "speech.js", "common.css"}:
        raise HTTPException(404)
    return FileResponse(Path(__file__).parent / "static" / name)
