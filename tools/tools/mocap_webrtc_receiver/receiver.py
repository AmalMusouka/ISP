#!/usr/bin/env python3
import argparse
import asyncio
import contextlib
import json
import time
from pathlib import Path
from typing import Any, Optional, Union

from aiohttp import web
from aiortc import RTCPeerConnection, RTCSessionDescription


class MocapReceiver:
    def __init__(self, dump_jsonl: Optional[str]) -> None:
        self.peer_connections: set[RTCPeerConnection] = set()
        self.connection_state = "new"
        self.definition_received = False
        self.frame_count = 0
        self.latest_frame_id: Optional[int] = None
        self.latest_timestamp: Optional[float] = None
        self._last_frame_count = 0
        self._last_stats_time = time.monotonic()
        self._dump_file = None

        if dump_jsonl:
            path = Path(dump_jsonl).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self._dump_file = path.open("a", encoding="utf-8", buffering=1)

    async def replace_peer(self, peer_connection: RTCPeerConnection) -> None:
        await self.close_peer_connections()
        self.peer_connections.add(peer_connection)
        self.connection_state = "connecting"

    async def close_peer_connections(self) -> None:
        if not self.peer_connections:
            return

        await asyncio.gather(*(pc.close() for pc in self.peer_connections), return_exceptions=True)
        self.peer_connections.clear()
        self.connection_state = "closed"

    async def close(self) -> None:
        await self.close_peer_connections()
        if self._dump_file:
            self._dump_file.close()
            self._dump_file = None

    def handle_message(self, channel_label: str, message: Union[str, bytes]) -> None:
        if isinstance(message, bytes):
            message = message.decode("utf-8", errors="replace")

        try:
            payload: dict[str, Any] = json.loads(message)
        except json.JSONDecodeError as exc:
            print(f"[receiver] invalid JSON on {channel_label}: {exc}")
            return

        payload_type = payload.get("type")
        if payload_type == "definition":
            self.definition_received = True
            bone_count = len(payload.get("boneIds") or [])
            print(f"[receiver] definition received: {bone_count} bones")
        elif payload_type == "frame":
            self.frame_count += 1
            if self.frame_count % 60 == 0:
                print(json.dumps(payload, indent=2)[:1000]) 
            frame_id = payload.get("frameId")
            self.latest_frame_id = frame_id if isinstance(frame_id, int) else self.latest_frame_id
            timestamp = payload.get("timestamp")
            self.latest_timestamp = timestamp if isinstance(timestamp, (int, float)) else self.latest_timestamp
        elif payload_type in {"hello", "status"}:
            print(f"[receiver] control {payload_type}: {payload}")
        else:
            print(f"[receiver] {channel_label}: {payload_type or 'unknown'}")

        if self._dump_file:
            record = {"channel": channel_label, "payload": payload}
            self._dump_file.write(json.dumps(record, separators=(",", ":"), ensure_ascii=False) + "\n")

    async def print_stats_forever(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            now = time.monotonic()
            elapsed = max(now - self._last_stats_time, 0.001)
            frames = self.frame_count - self._last_frame_count
            fps = frames / elapsed
            self._last_frame_count = self.frame_count
            self._last_stats_time = now
            print(
                "[receiver] "
                f"state={self.connection_state} "
                f"definition={self.definition_received} "
                f"fps={fps:.1f} "
                f"latestFrame={self.latest_frame_id}"
            )


async def offer(request: web.Request) -> web.Response:
    receiver: MocapReceiver = request.app["receiver"]

    try:
        params = await request.json()
    except json.JSONDecodeError:
        return web.json_response({"error": "invalid JSON"}, status=400)

    if params.get("type") != "offer" or not params.get("sdp"):
        return web.json_response({"error": "expected offer with SDP"}, status=400)

    peer_connection = RTCPeerConnection()
    await receiver.replace_peer(peer_connection)

    @peer_connection.on("connectionstatechange")
    async def on_connection_state_change() -> None:
        receiver.connection_state = peer_connection.connectionState
        print(f"[receiver] peer state: {peer_connection.connectionState}")
        if peer_connection.connectionState in {"failed", "closed"}:
            await peer_connection.close()
            receiver.peer_connections.discard(peer_connection)

    @peer_connection.on("datachannel")
    def on_datachannel(channel) -> None:
        print(f"[receiver] data channel: {channel.label}")

        @channel.on("message")
        def on_message(message) -> None:
            receiver.handle_message(channel.label, message)

    offer_description = RTCSessionDescription(sdp=params["sdp"], type=params["type"])
    await peer_connection.setRemoteDescription(offer_description)

    answer = await peer_connection.createAnswer()
    await peer_connection.setLocalDescription(answer)

    local_description = peer_connection.localDescription
    return web.json_response({"type": local_description.type, "sdp": local_description.sdp})


async def stats_context(app: web.Application):
    receiver: MocapReceiver = app["receiver"]
    task = asyncio.create_task(receiver.print_stats_forever())
    try:
        yield
    finally:
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task
        await receiver.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Receive MoCap skeleton JSON over WebRTC DataChannels.")
    parser.add_argument("--host", default="0.0.0.0", help="HTTP signaling host.")
    parser.add_argument("--port", type=int, default=8080, help="HTTP signaling port.")
    parser.add_argument("--dump-jsonl", default=None, help="Optional path for newline-delimited received JSON.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    app = web.Application()
    app["receiver"] = MocapReceiver(args.dump_jsonl)
    app.router.add_post("/offer", offer)
    app.cleanup_ctx.append(stats_context)

    print(f"[receiver] listening on http://{args.host}:{args.port}/offer")
    web.run_app(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
