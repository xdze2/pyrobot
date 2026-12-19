"""Move the robot and measure each step against an ArUco marker in view.

    uv run --with opencv-python-headless python scripts/motion_check.py STEPS [--out log.json]

STEPS is JSON:
  ["turn", deg]            closed-loop turn, counter-clockwise positive
  ["drive", speed, s]      open-loop drive (-1..1, like the page), for s seconds
  ["straight", cm]         closed-loop straight drive (when available)

After each step the marker pose is averaged over 5 frames. The summary
compares the gyro with the marker: turn ratio (camera / gyro rotation) and
distance driven (change of camera-to-marker-plane distance).
Put a marker (scripts/camera/make_boards.py) 25-80 cm in front of the robot.
"""

import argparse
import asyncio
import json
import sys
from dataclasses import asdict
from pathlib import Path

import websockets

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pyrobot.vision.markers import MarkerDetector  # noqa: E402


async def run(url: str, steps: list) -> list[dict]:
    detector = MarkerDetector()
    log: list[dict] = []
    async with websockets.connect(url, max_size=None) as ws:
        st = {"frame": None, "n": 0, "state": {}}
        events: asyncio.Queue = asyncio.Queue()

        async def reader():
            async for m in ws:
                if isinstance(m, bytes):
                    st["frame"], st["n"] = m, st["n"] + 1
                else:
                    d = json.loads(m)
                    if d["type"] == "state":
                        st["state"] = d
                    elif d["type"] == "goal_done":
                        await events.put(d)

        async def pinger():  # goals stop when their client goes silent
            while True:
                await ws.send(json.dumps({"type": "ping"}))
                await asyncio.sleep(0.2)

        tasks = [asyncio.create_task(reader()), asyncio.create_task(pinger())]

        async def look(step):
            await asyncio.sleep(0.4)  # robot settled, fresh frames
            seen = []
            while len(seen) < 5:
                n0 = st["n"]
                while st["n"] == n0:
                    await asyncio.sleep(0.01)
                seen.append(detector.detect(st["frame"]))
            markers = {}
            for i in set().union(*seen):
                ps = [asdict(p[i]) for p in seen if i in p]
                markers[i] = {
                    k: sum(p[k] for p in ps) / len(ps) for k in ps[0] if isinstance(ps[0][k], float)
                }
            entry = {"step": step, "heading": st["state"].get("heading"), "markers": markers}
            log.append(entry)
            txt = "  ".join(
                f"marker {i}: plane {m['plane_distance']:.3f} m, yaw {m['yaw']:+.2f}"
                for i, m in sorted(markers.items())
            ) or "no marker"
            print(f"{str(step):28s} heading {entry['heading']:+8.2f}  {txt}")

        await asyncio.sleep(0.5)
        await look(None)
        for step in steps:
            kind = step[0]
            if kind == "turn":
                await ws.send(json.dumps({"type": "turn", "angle": step[1]}))
                await asyncio.wait_for(events.get(), 15)
            elif kind == "straight":
                await ws.send(json.dumps({"type": "straight", "distance": step[1] / 100}))
                await asyncio.wait_for(events.get(), 30)
            elif kind == "drive":
                _, speed, duration = step
                t = 0.0
                while t < duration - 1e-9:
                    await ws.send(json.dumps({"type": "drive", "speed": speed, "turn": 0}))
                    await asyncio.sleep(0.05)
                    t += 0.05
                await ws.send(json.dumps({"type": "stop"}))
            await look(step)
        for task in tasks:
            task.cancel()
    return log


def summary(log: list[dict]) -> None:
    print("\nstep                          gyro turn  marker turn   moved (marker plane)")
    for prev, cur in zip(log, log[1:]):
        common = set(prev["markers"]) & set(cur["markers"])
        dh = cur["heading"] - prev["heading"]
        if not common:
            print(f"{str(cur['step']):28s} {dh:+9.2f}    (marker not seen)")
            continue
        i = min(common)
        a, b = prev["markers"][i], cur["markers"][i]
        # The marker's yaw decreases when the robot turns left (heading up).
        print(f"{str(cur['step']):28s} {dh:+9.2f}  {-(b['yaw'] - a['yaw']):+9.2f}   "
              f"{(a['plane_distance'] - b['plane_distance']) * 1000:+7.1f} mm closer")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("steps", help="JSON list of steps")
    parser.add_argument("--url", default="ws://robot.local:8000/ws")
    parser.add_argument("--out", help="save the log as JSON")
    args = parser.parse_args()
    log = asyncio.run(run(args.url, json.loads(args.steps)))
    summary(log)
    if args.out:
        Path(args.out).write_text(json.dumps(log, indent=1))


if __name__ == "__main__":
    main()
