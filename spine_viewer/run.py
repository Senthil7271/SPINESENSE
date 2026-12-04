"""WebSocket + HTTP server bridging BGK-RA6E2 3-MPU telemetry to the 29-joint 3D viewer."""

from __future__ import annotations

import argparse
import asyncio
import functools
import http.server
import json
import socketserver
import threading
import time
from pathlib import Path
from typing import Set

import websockets

from core import SpineKinematicsPipeline
from sources import RttSource, SerialSource, SimSource


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def translate_path(self, path: str) -> str:
        clean = path.split("?", 1)[0].split("#", 1)[0]
        if clean.startswith("/mobile_app"):
            rel = clean[len("/mobile_app"):].lstrip("/") or "index.html"
            mobile_root = (Path(self.directory).parent / "mobile_app").resolve()
            candidate = (mobile_root / rel).resolve()
            if candidate == mobile_root or mobile_root in candidate.parents:
                return str(candidate)
        return super().translate_path(path)

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        super().end_headers()

    def log_message(self, format: str, *args: object) -> None:  # noqa: A002
        return


def start_http_server(directory: Path, port: int) -> None:
    handler = functools.partial(_QuietHandler, directory=str(directory))
    httpd = socketserver.TCPServer(("127.0.0.1", port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()


async def serve(args: argparse.Namespace) -> None:
    pipeline = SpineKinematicsPipeline(height_m=args.height, yaw_tau_s=args.tau)
    clients: Set[websockets.WebSocketServerProtocol] = set()

    if args.sim:
        source = SimSource(hz=50.0, realtime=True)
        mode_label = "Simulator (50 Hz)"
    elif args.port:
        source = SerialSource(port=args.port, baudrate=args.baud)
        mode_label = f"Serial ({args.port})"
    else:
        source = RttSource(rtt_address=args.rtt_addr)
        mode_label = f"BGK-RA6E2 SEGGER RTT ({source.rtt_address})"

    loop = asyncio.get_running_loop()
    frame_queue: asyncio.Queue = asyncio.Queue(maxsize=8)
    stop_event = threading.Event()

    def producer() -> None:
        try:
            for item in source.frames():
                if stop_event.is_set():
                    break
                def _put(x: object = item) -> None:
                    if frame_queue.full():
                        try:
                            frame_queue.get_nowait()
                        except asyncio.QueueEmpty:
                            pass
                    frame_queue.put_nowait(x)
                loop.call_soon_threadsafe(_put)
        except Exception as exc:  # pragma: no cover
            print(f"[Source error] {exc}")

    threading.Thread(target=producer, daemon=True).start()

    async def ws_handler(ws: websockets.WebSocketServerProtocol) -> None:
        clients.add(ws)
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    continue
                cmd = msg.get("cmd")
                if cmd == "calibrate":
                    pipeline.calibrate()
                    if hasattr(source, "send_command"):
                        source.send_command(b"0")
                elif cmd == "reset_yaw":
                    pipeline.reset_yaw()
                elif cmd == "height" and "value" in msg:
                    pipeline.set_height(float(msg["value"]))
        finally:
            clients.discard(ws)

    async def broadcast_loop() -> None:
        last_t: float | None = None
        last_haptic: bool | None = None
        while True:
            t_s, mask, accels, gyros = await frame_queue.get()
            dt = 0.02 if last_t is None else max(0.002, min(0.2, t_s - last_t))
            last_t = t_s

            state = pipeline.step(accels, gyros, dt, online_mask=mask)
            state["t_s"] = round(t_s, 3)
            state["mode"] = mode_label

            haptic_now = bool(state["slouch"]["haptic_active"])
            if hasattr(source, "send_command") and getattr(source, "bidirectional", False):
                if last_haptic is None or haptic_now != last_haptic:
                    if source.send_command(b"1" if haptic_now else b"0"):
                        last_haptic = haptic_now

            if clients:
                payload = json.dumps(state)
                await asyncio.gather(*(c.send(payload) for c in list(clients)), return_exceptions=True)

    http_dir = Path(__file__).resolve().parent
    start_http_server(http_dir, args.http_port)

    print(f"Source   : {mode_label}")
    print(f"Viewer   : http://localhost:{args.http_port}/viewer.html")
    print(f"WebSocket: ws://localhost:{args.ws_port}")
    print("Press Ctrl+C to stop.")

    async with websockets.serve(ws_handler, "127.0.0.1", args.ws_port):
        try:
            await broadcast_loop()
        finally:
            stop_event.set()
            if hasattr(source, "close"):
                source.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="BGK-RA6E2 3-MPU 29-Joint Spine Viewer Server")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--rtt", action="store_true", help="Stream live from BGK-RA6E2 via SEGGER RTT (default)")
    group.add_argument("--sim", action="store_true", help="Run built-in 50 Hz spine motion simulator")
    group.add_argument("--port", type=str, help="Read SPINE frames from serial COM port")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--rtt-addr", type=str, default=None, help="Override _SEGGER_RTT hex address")
    parser.add_argument("--height", type=float, default=1.75, help="Subject height in meters (default 1.75)")
    parser.add_argument("--tau", type=float, default=15.0, help="Yaw high-pass time constant in seconds")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket port (default 8765)")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP viewer port (default 8080)")
    args = parser.parse_args()

    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        time.sleep(0.05)


if __name__ == "__main__":
    main()
