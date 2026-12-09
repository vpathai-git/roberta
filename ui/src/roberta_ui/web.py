"""Web UI for humans. TODO (Task 4): the actual page; API endpoints are ready."""

from __future__ import annotations

import os

from fastapi import FastAPI, HTTPException, Response
from pydantic import BaseModel, Field

from roberta_control import CommandRefused
from roberta_ui import devices

app = FastAPI(title="roberta")


class Drive(BaseModel):
    left: int = Field(ge=-100, le=100)
    right: int = Field(ge=-100, le=100)
    ms: int = Field(default=500, ge=0, le=5000)


@app.get("/api/image.png")
def image() -> Response:
    return Response(devices.camera().get_frame().color_png(), media_type="image/png")


@app.post("/api/drive")
def drive(cmd: Drive) -> dict:
    try:
        devices.robot().drive(cmd.left, cmd.right, cmd.ms)
    except CommandRefused as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return {"ok": True}


@app.post("/api/stop")
def stop() -> dict:
    devices.robot().stop()
    return {"ok": True}


@app.get("/api/status")
def status() -> dict:
    return devices.robot().status()


def main() -> None:
    import uvicorn

    uvicorn.run(app, host="127.0.0.1", port=int(os.environ.get("ROBERTA_WEB_PORT", "8000")))
