"""モデルや GPU を使わずに音声入力の契約を確認する。"""
import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from fastapi.testclient import TestClient

from app.speech import MAX_BYTES, RATE, app


def test_transcription():
    model = Mock()
    model.transcribe.return_value = (iter([SimpleNamespace(text="赤い箱を"),
                                          SimpleNamespace(text="右に。")]), None)
    app.state.model = model
    app.state.lock = asyncio.Lock()
    client = TestClient(app)
    pcm = b"\x00\x80\x00\x40" * (RATE // 2)
    result = client.post("/transcribe", content=pcm,
                         headers={"Content-Type": "application/octet-stream"})
    assert result.json()["text"] == "赤い箱を右に。"
    assert result.json()["elapsed_ms"] >= 0
    args, kwargs = model.transcribe.call_args
    assert args[0].shape == (RATE,)
    np.testing.assert_array_equal(args[0][:2], [-1, 0.5])
    assert kwargs["language"] == "ja" and kwargs["vad_filter"]


def test_invalid_audio():
    client = TestClient(app)
    assert client.post("/transcribe", content=b"text").status_code == 415
    for size, status in [(0, 400), (8001, 400), (MAX_BYTES + 2, 413)]:
        result = client.post("/transcribe", content=bytes(size),
                             headers={"Content-Type": "application/octet-stream"})
        assert result.status_code == status


def test_mangar_browser_access():
    client = TestClient(app)
    for origin in ("http://localhost:8000", "http://127.0.0.1:8000"):
        response = client.get("/health", headers={"Origin": origin})
        assert response.json()["ready"]
        assert response.headers["access-control-allow-origin"] == origin
        response = client.options("/transcribe", headers={
            "Origin": origin, "Access-Control-Request-Method": "POST",
            "Access-Control-Request-Headers": "content-type",
        })
        assert response.status_code == 200
    response = client.get("/health", headers={"Origin": "https://example.org"})
    assert "access-control-allow-origin" not in response.headers
