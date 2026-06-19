# mocopi → GMR Receiver

Streams full-body motion capture from the Sony mocopi app on your phone straight onto a simulated humanoid robot. You move, the robot moves.
Implemented for the wbcd competition held in Vienna 2026 by the IEEE internation conference for robotics and automation, as a member of the team representing the faculty of Mathematics and Physics, Univerzita Karlova that grabbed 2nd place for logistics picking.

## What it actually does

The mocopi app captures your body's skeleton (27 bones) using its sensors and streams it over WebRTC. This script:

1. Acts as a WebRTC signaling server that the mocopi app connects to.
2. Receives skeleton frames (bone positions + rotations) over a WebRTC DataChannel.
3. Converts mocopi's bone data into the format [GMR](https://github.com/YanjieZe/GMR) (General Motion Retargeting) expects — this means walking the skeleton hierarchy to get world-space poses, converting from Unity's coordinate system to MuJoCo's, centering on the hips, and clamping the feet to the ground.
4. Feeds each frame into GMR, which solves inverse kinematics to map your pose onto a robot's joints.
5. Renders the result live in a MuJoCo viewer window.

There's no recording or playback here — it's a live pass-through pipeline. Move in front of your phone, see the robot move on your screen a fraction of a second later.

## Two scripts: `receiver.py` and `receiver_to_gmr.py`

There are actually two scripts here, meant to be used in order:

- **`receiver.py`** is the bare WebRTC signaling server with no GMR involved at all. It just accepts the connection from the mocopi app, prints the bone definition once a connection is made, logs FPS once a second, and (every 60th frame) dumps a snippet of the raw frame JSON to the terminal. Use this first to confirm the phone and PC can actually talk to each other and that frames are arriving, before worrying about robots or retargeting at all.
- **`receiver_to_gmr.py`** is the full pipeline: same WebRTC receiving logic, plus the conversion step that turns mocopi's raw bones into GMR's expected format and feeds them into a live MuJoCo viewer.

In short: `receiver.py` proves mocopi → your PC works. `receiver_to_gmr.py` takes it the rest of the way, PC → GMR → robot.

### Running the test receiver

```bash
python receiver.py --dump-jsonl frames.jsonl
```

Connect the mocopi app to `http://<your-pc-ip>:8080/offer` exactly as described below. Once connected you should see `definition received: 27 bones`, then a steady `fps=...` line every second, and every 60th frame a chunk of raw JSON showing bone IDs, positions, and rotations. If you see that, the capture side is working and any problems afterward are in the GMR conversion step, not the network connection. The optional `--dump-jsonl` flag writes every message to disk if you want to inspect or replay it later.

## Requirements

- Python 3.10+ with `aiohttp`, `aiortc`, `numpy`, `scipy`, and GMR installed (`pip install -e .` from the GMR repo).
- The Sony mocopi app and 6 mocopi sensors, calibrated and connected in the app.
- Your phone and PC on the same local network.

## Running it

```bash
python receiver_to_gmr.py --robot unitree_g1 --height 1.75
```

Arguments:

| Flag | Default | What it does |
|---|---|---|
| `--robot` | `unitree_g1` | Which robot GMR retargets onto. Must match a robot GMR has an IK config for. |
| `--height` | `1.6` | Your height in metres. Used to scale your movements onto the robot's proportions — get this right or the pose will look off. |
| `--host` | `0.0.0.0` | Address the signaling server listens on. |
| `--port` | `8080` | Port the signaling server listens on. |
| `--dump-jsonl` | none | If set, logs every message received (definition + frames) to this file, useful for debugging. |

On startup it prints the URL it's listening on, e.g. `http://0.0.0.0:8080/offer`.

## Connecting from the mocopi app

1. Find your PC's local IP address (`ipconfig` on Windows, `ifconfig`/`ip a` on Mac/Linux).
2. In the mocopi app, point it at `http://<your-pc-ip>:8080/offer`.
3. Calibrate your sensors in the app as usual, then start streaming.
4. The terminal will show `state=connected definition=True` once it's receiving frames, and a MuJoCo window will open showing the robot.

## How the conversion works, in short

Mocopi's skeleton has an unusual hierarchy — your arms are technically children of a head-chain bone, and your legs are children of the hips bone, rather than both branching from the spine the way most rigs assume. The script walks that hierarchy to compute each bone's true position and rotation in world space, re-centers everything on the hips, rotates the whole skeleton from Unity's coordinate system into the one GMR/MuJoCo expects, and pushes the skeleton down (or up) so the lowest foot always touches the ground. That cleaned-up frame is what gets handed to GMR for IK solving.

## Known limitations

- Frame rate from the phone fluctuates (varies with WiFi conditions), which can show up as slight jitter on the robot — a smoothing buffer would help if this bothers you.
- Only tested against the `unitree_g1` robot and its `bvh_nokov` IK config.
- If the robot appears in a T-pose and doesn't move, the most common cause is the mocopi app not actually streaming yet, or the `--height` being wildly wrong for your body.
