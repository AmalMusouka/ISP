#!/usr/bin/env python3
import argparse
import asyncio
import contextlib
import json
import queue
import threading
import time
import numpy as np
from pathlib import Path
from typing import Any, Optional, Union

from aiohttp import web
from aiortc import RTCPeerConnection, RTCSessionDescription
from scipy.spatial.transform import Rotation as R

from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting import RobotMotionViewer


MOCOPI_TO_GMR: dict[int, str] = {
    0:  "Hips",
    1:  "Spine",
    2:  "Spine1",
    3:  "Spine2",
    4:  "Spine3",
    5:  "Neck",
    6:  "Head",
    11: "LeftShoulder",
    12: "LeftArm",
    13: "LeftForeArm",
    14: "LeftHand",
    15: "RightShoulder",
    16: "RightArm",
    17: "RightForeArm",
    18: "RightHand",
    19: "LeftUpLeg",
    20: "LeftLeg",
    21: "LeftFoot",
    22: "LeftToeBase",
    23: "RightUpLeg",
    24: "RightLeg",
    25: "RightFoot",
    26: "RightToeBase",
}

COORD_MATRIX = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
COORD_QUAT = R.from_matrix(COORD_MATRIX).as_quat(scalar_first=True)


def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def quat_rotate(q, v):
    return R.from_quat([q[1], q[2], q[3], q[0]]).apply(v)


def compute_global_poses(bone_ids, parent_ids, local_positions, local_rotations):
    index_of = {bid: i for i, bid in enumerate(bone_ids)}
    n = len(bone_ids)

    global_rots = [None] * n
    global_pos  = [None] * n

    for i, bone_id in enumerate(bone_ids):
        rx, ry, rz, rw = local_rotations[i]
        local_q = np.array([rw, rx, ry, rz])
        local_p = np.array(local_positions[i])

        parent_id = parent_ids[i]
        if parent_id == -1:
            global_rots[i] = local_q
            global_pos[i]  = local_p
        else:
            pi = index_of[parent_id]
            global_rots[i] = quat_mul(global_rots[pi], local_q)
            global_pos[i]  = global_pos[pi] + quat_rotate(global_rots[pi], local_p)

    return global_rots, global_pos


def mocopi_frame_to_gmr(payload: dict, parent_ids: list) -> Optional[dict]:
    if payload.get("type") != "frame":
        return None

    bone_ids  = payload["boneIds"]
    positions = payload["positions"]
    rotations = payload["rotations"]

    global_rots, global_pos = compute_global_poses(bone_ids, parent_ids, positions, rotations)

    hips_idx = bone_ids.index(0)
    hips_pos = global_pos[hips_idx].copy()
    global_pos = [p - hips_pos for p in global_pos]

    gmr_frame = {}
    for i, bone_id in enumerate(bone_ids):
        name = MOCOPI_TO_GMR.get(bone_id)
        if name is None:
            continue
        gmr_frame[name] = [
            global_pos[i] @ COORD_MATRIX.T,
            quat_mul(COORD_QUAT, global_rots[i]),
        ]

    if "LeftFoot" in gmr_frame and "LeftToeBase" in gmr_frame:
        gmr_frame["LeftFootMod"]  = [gmr_frame["LeftFoot"][0],  gmr_frame["LeftToeBase"][1]]
        gmr_frame["RightFootMod"] = [gmr_frame["RightFoot"][0], gmr_frame["RightToeBase"][1]]

    foot_zs = [gmr_frame[b][0][2] for b in ["LeftToeBase", "RightToeBase", "LeftFoot", "RightFoot"] if b in gmr_frame]
    if foot_zs:
        ground_z = min(foot_zs)
        for name in gmr_frame:
            pos = gmr_frame[name][0].copy()
            pos[2] -= ground_z
            gmr_frame[name] = [pos, gmr_frame[name][1]]

    return gmr_frame or None


def retarget_loop(frame_queue: queue.Queue, robot: str, height: float) -> None:
    retarget = GMR(src_human="bvh_nokov", tgt_robot=robot, actual_human_height=height)
    viewer = RobotMotionViewer(robot_type=robot)

    while True:
        try:
            frame = frame_queue.get(timeout=1.0)
        except queue.Empty:
            continue

        try:
            qpos = retarget.retarget(frame)
        except Exception as e:
            print(f"[gmr] retarget error: {e}")
            continue

        viewer.step(root_pos=qpos[:3], root_rot=qpos[3:7], dof_pos=qpos[7:], rate_limit=False)


class MocapReceiver:
    def __init__(self, dump_jsonl: Optional[str], frame_queue: queue.Queue) -> None:
        self.peer_connections: set[RTCPeerConnection] = set()
        self.connection_state = "new"
        self.definition_received = False
        self.frame_count = 0
        self.latest_frame_id: Optional[int] = None
        self.latest_timestamp: Optional[float] = None
        self._last_frame_count = 0
        self._last_stats_time = time.monotonic()
        self._frame_queue = frame_queue
        self._parent_ids: Optional[list] = None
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
            self._parent_ids = payload.get("parentBoneIds", [])
            self.definition_received = True
            print(f"[receiver] definition received: {len(payload.get('boneIds') or [])} bones")

        elif payload_type == "frame" and channel_label == "mocap.frames":
            self.frame_count += 1
            frame_id = payload.get("frameId")
            self.latest_frame_id = frame_id if isinstance(frame_id, int) else self.latest_frame_id
            timestamp = payload.get("timestamp")
            self.latest_timestamp = timestamp if isinstance(timestamp, (int, float)) else self.latest_timestamp

            if self._parent_ids is not None:
                gmr_frame = mocopi_frame_to_gmr(payload, self._parent_ids)
                if gmr_frame:
                    if self._frame_queue.full():
                        try:
                            self._frame_queue.get_nowait()
                        except queue.Empty:
                            pass
                    try:
                        self._frame_queue.put_nowait(gmr_frame)
                    except queue.Full:
                        pass

        elif payload_type in {"hello", "status"}:
            print(f"[receiver] control {payload_type}: {payload}")

        else:
            if payload_type != "frame":
                print(f"[receiver] {channel_label}: {payload_type or 'unknown'}")

        if self._dump_file:
            self._dump_file.write(
                json.dumps({"channel": channel_label, "payload": payload}, separators=(",", ":"), ensure_ascii=False) + "\n"
            )

    async def print_stats_forever(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            now = time.monotonic()
            elapsed = max(now - self._last_stats_time, 0.001)
            fps = (self.frame_count - self._last_frame_count) / elapsed
            self._last_frame_count = self.frame_count
            self._last_stats_time = now
            print(
                f"[receiver] state={self.connection_state} "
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

    local = peer_connection.localDescription
    return web.json_response({"type": local.type, "sdp": local.sdp})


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
    parser = argparse.ArgumentParser(description="Receive mocopi skeleton data over WebRTC and retarget to a robot via GMR.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--dump-jsonl", default=None, help="Optional path to log all received messages.")
    parser.add_argument("--robot", default="unitree_g1")
    parser.add_argument("--height", type=float, default=1.6, help="Your height in metres.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    frame_queue: queue.Queue = queue.Queue(maxsize=10)

    threading.Thread(
        target=retarget_loop,
        args=(frame_queue, args.robot, args.height),
        daemon=True,
    ).start()

    app = web.Application()
    app["receiver"] = MocapReceiver(args.dump_jsonl, frame_queue)
    app.router.add_post("/offer", offer)
    app.cleanup_ctx.append(stats_context)

    print(f"[receiver] listening on http://{args.host}:{args.port}/offer")
    web.run_app(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()