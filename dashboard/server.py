"""FastAPI + WebSocket dashboard.

Serves a live top-down view of the swarm. The simulation runs as a background task on the same
event loop as the web server, so the dashboard is reading the controller's real state rather
than a replay — what you see on screen is what the agents actually believe.

    python -m swarm_control.runner missions/patrol_jammer.yaml --dashboard
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import logging
from pathlib import Path
from typing import Any

log = logging.getLogger(__name__)

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from starlette.staticfiles import StaticFiles

STATIC = Path(__file__).parent / "static"
FRAME_RATE_HZ = 15.0


def create_app(runner: Any, *, realtime: bool = True) -> FastAPI:
    control = {"paused": False}

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI):
        await runner.start()
        task = asyncio.create_task(_sim_loop(runner, control, realtime))
        try:
            yield
        finally:
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task

    app = FastAPI(title="VespaSim swarm dashboard", lifespan=lifespan)
    app.mount("/static", StaticFiles(directory=str(STATIC)), name="static")

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC / "index.html")

    @app.websocket("/ws")
    async def ws(sock: WebSocket) -> None:
        await sock.accept()
        await sock.send_text(json.dumps({"type": "static", **runner.static_snapshot()}))
        sender = asyncio.create_task(_send_frames(sock, runner, control))
        receiver = asyncio.create_task(_receive_controls(sock, runner, control))
        done, pending = await asyncio.wait(
            {sender, receiver}, return_when=asyncio.FIRST_COMPLETED
        )
        for t in pending:
            t.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await t

    return app


async def _sim_loop(runner: Any, control: dict, realtime: bool) -> None:
    while True:
        if not control["paused"]:
            await runner.step()
        await asyncio.sleep(runner.dt if realtime else 0)


async def _send_frames(sock: WebSocket, runner: Any, control: dict) -> None:
    period = 1.0 / FRAME_RATE_HZ
    try:
        while True:
            frame = runner.snapshot()
            frame["type"] = "frame"
            frame["paused"] = control["paused"]
            await sock.send_text(json.dumps(frame))
            await asyncio.sleep(period)
    except (WebSocketDisconnect, RuntimeError):
        return


async def _receive_controls(sock: WebSocket, runner: Any, control: dict) -> None:
    while True:
        try:
            raw = await sock.receive_text()
        except (WebSocketDisconnect, RuntimeError):
            return
        # A malformed or unknown control must not drop the connection — the client would lose
        # the live view over a single bad frame. Parse errors are per-message, not fatal.
        try:
            msg = json.loads(raw)
            cmd, value = msg.get("cmd"), msg.get("value")
            if cmd == "behavior":
                runner.controller.set_behavior(value)
            elif cmd == "shape":
                runner.controller.set_formation_shape(value)
            elif cmd == "pause":
                control["paused"] = bool(value)
        except (json.JSONDecodeError, AttributeError, ValueError) as exc:
            log.warning("ignoring bad control message %r: %s", raw[:120], exc)


def serve(runner: Any, *, host: str = "127.0.0.1", port: int = 8000, realtime: bool = True) -> int:
    import uvicorn

    uvicorn.run(create_app(runner, realtime=realtime), host=host, port=port, log_level="warning")
    return 0
