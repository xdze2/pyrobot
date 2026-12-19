"""Web server: serves the page, streams camera + sensors, receives commands.

WebSocket /ws protocol
  server -> client
    binary frames: one JPEG camera image each
    {"type": "hello", "config": {...}}
    {"type": "tof", "t": s, "distance": [64 mm], "valid": [64 bool]}
    {"type": "state", "left": p, "right": p, "heading": deg, "rate": deg/s,
     "pose": {x, y, heading}, "camera_fps": f, "recording": bool, ...}
     (5 Hz; heading CCW positive; pose = position on the map, metres)
    {"type": "map", "cell_m": m, "size": n, "data": base64 n*n bytes (0 free,
     128 unknown, 255 occupied; row 0 = lowest y), "pose": {...},
     "landmarks": [{id, x, y, n}], ...}
    {"type": "markers", "markers": [{id, corners: 4 x [x, y] px, distance,
     bearing}]}  ArUco markers in the latest frame (~4 Hz, needs OpenCV)
    {"type": "landmarks", "landmarks": [...]}  when a marker is placed/moved
    {"type": "graph", "stops": [{x, y, ellipse}], "markers": [{id, x, y,
     ellipse}], "sightings": [[stop, id]], "reduced_cost", "dof", "status"}
     graph SLAM (slam_live.py), it corrects the pose; ellipse = 95 %:
     [half length m, half width m, direction deg]
  client -> server
    {"type": "drive", "speed": -1..1, "turn": -1..1}  repeat every ~100 ms
    {"type": "stop"}
    {"type": "ping"}  repeat every ~200 ms: a goal (turn, scan, goto...) stops
      when the client that started it is silent for contact_timeout_s
    {"type": "turn", "angle": deg}  turn in place, CCW positive; cancelled
      by any drive/stop -> {"type": "goal_done", "status": "done"|"timeout"|...}
    {"type": "straight", "distance": m}  drive straight (max 1 m), negative =
      backward; distance estimated from the speed model (no encoders)
    {"type": "scan"}  turn to the stops of cfg.scan_offsets_deg, collect ToF
      readings, add them to the map -> goal_done (with "match") + map
    {"type": "map_reset"}  empty map, robot back at the origin
    {"type": "goto", "x": m, "y": m}  plan a path on the map and follow it
      -> {"type": "route", "path": [[x, y], ...], "status": ...}, goal_done
    {"type": "reset_heading"}
    {"type": "record_start", "name": str}  /  {"type": "record_stop"}
      -> {"type": "record_saved", "path": str, "rows": n}  (JSONL on the robot)
"""

import argparse
import asyncio
import json
import logging
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from pyrobot.config import Config
from pyrobot.control import Scan, Straight, Turn
from pyrobot.hardware import Hardware, create_hardware
from pyrobot.mapping import Mapper
from pyrobot.navigation import Route, plan_path
from pyrobot.recorder import Recorder
from pyrobot.slam_live import LiveGraph
from pyrobot.robot import Robot

log = logging.getLogger("pyrobot")

WEB_DIR = Path(__file__).parent / "web"


class Client:
    """One browser. Only the latest frame and latest message of each type
    are kept, so a slow connection skips frames instead of lagging."""

    def __init__(self, ws: WebSocket):
        self.ws = ws
        self._wake = asyncio.Event()
        self._frame: bytes | None = None
        self._messages: dict[str, dict] = {}

    def push_frame(self, jpeg: bytes) -> None:
        self._frame = jpeg
        self._wake.set()

    def push(self, msg: dict) -> None:
        self._messages[msg["type"]] = msg
        self._wake.set()

    async def send_loop(self) -> None:
        try:
            while True:
                await self._wake.wait()
                self._wake.clear()
                messages, self._messages = self._messages, {}
                for msg in messages.values():
                    await self.ws.send_text(json.dumps(msg))
                if self._frame is not None:
                    frame, self._frame = self._frame, None
                    await self.ws.send_bytes(frame)
        except (WebSocketDisconnect, RuntimeError):
            pass  # connection closed; the receive side cleans up


class Hub:
    def __init__(self):
        self.clients: set[Client] = set()
        self._frame_times: list[float] = []
        self.last_frame: bytes | None = None
        self.last_frame_t = 0.0

    def publish_frame(self, jpeg: bytes) -> None:
        now = time.monotonic()
        self.last_frame, self.last_frame_t = jpeg, now
        self._frame_times = [t for t in self._frame_times if now - t < 2.0] + [now]
        for client in self.clients:
            client.push_frame(jpeg)

    def publish(self, msg: dict) -> None:
        for client in self.clients:
            client.push(msg)

    @property
    def camera_fps(self) -> float:
        now = time.monotonic()
        return round(len([t for t in self._frame_times if now - t < 2.0]) / 2.0, 1)


def create_app(cfg: Config, hw: Hardware) -> FastAPI:
    robot = Robot(hw.motors, cfg, imu=hw.imu)
    hub = Hub()
    recorder = Recorder(cfg, robot)
    mapper = Mapper(cfg)
    graph = LiveGraph(cfg)
    map_file = Path(cfg.map_file).expanduser()
    if map_file.exists():
        if mapper.load(map_file, 0.0):  # the IMU heading starts at 0
            log.info("map loaded from %s; robot not located yet", map_file)
        else:
            bad = map_file.with_name(map_file.name + ".bad")
            log.warning("starting with an empty map; the old file is kept as %s", bad)
            try:
                map_file.replace(bad)
            except OSError:
                log.exception("could not set the old map aside")

    def save_map() -> None:
        try:
            mapper.save(map_file, imu_heading())
        except OSError:
            log.exception("could not save the map")

    # The goal object started here, for its data, and the client behind it.
    goals = {"active": None, "owner": None}

    def imu_heading() -> float:
        return hw.imu.state.heading if hw.imu else 0.0

    def start_goal(goal, owner: Client) -> None:
        robot.start_goal(goal)  # cancels (and reports) the previous one first
        goals["active"], goals["owner"] = goal, owner

    def on_goal_done(result: dict) -> None:
        goal, goals["active"] = goals["active"], None
        if isinstance(goal, Route):
            log.info("route %s", result)
            hub.publish({"type": "route", "path": [], "status": result["status"]})
        if isinstance(goal, Scan) and goal.readings:
            t0 = time.monotonic()
            result = result | {"match": mapper.add_scan(goal.readings)}
            if result["match"]["matched"]:
                graph.fix(mapper.x, mapper.y, mapper.heading_offset)
            log.info("scan added in %.0f ms: %s", (time.monotonic() - t0) * 1000, result["match"])
            hub.publish(mapper.message(imu_heading()))
            save_map()
        hub.publish({"type": "goal_done", **result})

    robot.on_goal_done = on_goal_done

    def clear_graph() -> None:
        graph.clear()
        hub.publish(graph.message)

    async def graph_loop():
        loop = asyncio.get_running_loop()
        while True:
            await asyncio.sleep(0.5)
            if await graph.update(lambda fn, *args: loop.run_in_executor(None, fn, *args)):
                position = graph.position()
                if position is not None and mapper.localized:
                    mapper.from_graph(*position, graph.markers())
                hub.publish(graph.message)

    async def odometry_loop():
        """Dead reckoning from the wheel powers, whatever drives them."""
        period = 1 / cfg.control_rate_hz
        last = time.monotonic()
        was_handled = False
        while True:
            await asyncio.sleep(period)
            now = time.monotonic()
            dt, last = now - last, now
            handled = robot.handled
            if handled and not was_handled:
                mapper.carried()
                log.info("robot lifted: position on the map unknown")
            was_handled = handled
            if robot.imu_ready and not handled:
                heading = hw.imu.state.heading
                mapper.odometry(robot.left, robot.right, heading, min(dt, 0.1))
                if mapper.localized:
                    known = {k: m for k, m in mapper.landmarks.items() if m.anchored}
                    graph.row(now, robot.left, robot.right, heading, mapper.pose(heading), known)
            if graph.active and (handled or not robot.imu_ready or not mapper.localized):
                clear_graph()  # the path is cut

    live = {"stop": None, "t": 0.0}

    def map_frame(frame: dict) -> None:
        """Single ToF frames between scans: once per stop when still (full
        trust in the pose), weakly at 5 Hz while moving (estimated pose)."""
        if not robot.imu_ready or robot.handled:
            return
        if isinstance(robot.goal, Scan):
            return  # the scan adds its own, matched, readings
        rate, now = abs(hw.imu.state.rate), time.monotonic()
        heading = hw.imu.state.heading
        if robot.stopped_since is not None and rate < 3.0:
            if now - robot.stopped_since > 0.5 and live["stop"] != robot.stopped_since:
                live["stop"] = robot.stopped_since
                mapper.add_frame(frame["distance"], frame["valid"], heading, 0.5)
        elif rate < 30.0 and now - live["t"] >= 0.2:
            live["t"] = now
            mapper.add_frame(frame["distance"], frame["valid"], heading, 0.2)

    async def map_loop():
        k = 0
        while True:
            await asyncio.sleep(1.0)
            if mapper.dirty and hub.clients:
                hub.publish(mapper.message(imu_heading()))
            k += 1
            if k % 30 == 0 and hw.imu and hw.imu.state.calibrated:
                save_map()

    async def marker_loop():
        """Markers in the camera image, for the page; while the robot stands
        still (sharp image, known pose) they are also placed on the map."""
        try:
            from pyrobot.vision.markers import MarkerDetector

            detector = MarkerDetector(cfg)
        except Exception as e:  # no OpenCV on this machine
            log.warning("no marker detection: %s", e)
            return
        loop = asyncio.get_running_loop()
        done_t = 0.0
        while True:
            await asyncio.sleep(0.25)
            frame, frame_t = hub.last_frame, hub.last_frame_t
            if frame is None or frame_t == done_t:
                continue
            done_t = frame_t
            poses = await loop.run_in_executor(None, detector.detect, frame)
            recorder.latest_markers = {"t": round(frame_t, 4), "seen": [
                {"id": i, "forward": round(p.forward, 4), "right": round(p.right, 4),
                 "facing": round(p.facing, 2), "side_px": round(p.side_px, 1),
                 "corners": p.corners} for i, p in poses.items()
            ]}
            graph.frame(frame_t, recorder.latest_markers["seen"])
            hub.publish({"type": "markers", "markers": [
                {"id": i, "corners": p.corners, "distance": round(p.distance, 3),
                 "bearing": round(p.bearing, 2)} for i, p in poses.items()
            ]})
            still = (
                poses
                and robot.imu_ready
                and not robot.handled
                and robot.stopped_since is not None
                and frame_t - robot.stopped_since > 0.3  # taken after the stop
                and abs(hw.imu.state.rate) < 3.0
                and not isinstance(goals["active"], Straight)
            )
            if still:
                events = []
                for i, p in poses.items():
                    if p.distance < 2.5 and p.side_px > 25:
                        events.append(mapper.see_marker(
                            i, p.forward, p.right, hw.imu.state.heading, p.facing,
                            correct=not graph.trusted))
                for e in events:
                    if e["action"] in ("located", "lost", "moved, forgotten"):
                        log.info("marker %s: %s", e["id"], e)
                    if e["action"] == "moved, forgotten":
                        clear_graph()  # it holds the old place
                hub.publish(mapper.landmarks_message(events))

    async def state_loop():
        while True:
            hub.publish(
                {
                    "type": "state",
                    **robot.state(),
                    "pose": mapper.pose(imu_heading()).as_dict(),
                    "localized": mapper.localized,
                    "camera_fps": hub.camera_fps,
                    "clients": len(hub.clients),
                    "recording": recorder.recording,
                }
            )
            await asyncio.sleep(0.2)

    async def keep_running(name: str, loop_fn, stop_robot: bool) -> None:
        """Restart a background loop that crashed, instead of losing it."""
        while True:
            try:
                return await loop_fn()
            except Exception:
                log.exception("%s loop crashed, restarting it", name)
                if stop_robot:
                    robot.stop()
            await asyncio.sleep(1.0)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        loop = asyncio.get_running_loop()

        def from_thread(fn):
            """Sensor threads hand their data over to the event loop."""

            def callback(data):
                try:
                    loop.call_soon_threadsafe(fn, data)
                except RuntimeError:
                    pass  # loop closed during shutdown

            return callback

        if hw.camera:
            try:
                hw.camera.start(from_thread(hub.publish_frame))
            except Exception:
                log.exception("camera failed to start")
        if hw.tof:

            def on_tof(frame):
                recorder.latest_tof = frame
                if hasattr(robot.goal, "on_tof"):
                    robot.goal.on_tof(frame)
                map_frame(frame)
                hub.publish({"type": "tof", **frame})

            hw.tof.start(from_thread(on_tof))
        if hw.imu:
            hw.imu.start()

        tasks = [
            asyncio.create_task(keep_running(name, loop_fn, stop_robot))
            for name, loop_fn, stop_robot in (
                ("watchdog", robot.watchdog_loop, True),
                ("control", robot.control_loop, True),
                ("odometry", odometry_loop, True),
                ("state", state_loop, False),
                ("recorder", recorder.loop, False),
                ("marker", marker_loop, False),
                ("map", map_loop, False),
                ("graph", graph_loop, False),
            )
        ]
        try:
            yield
        finally:
            for task in tasks:
                task.cancel()
            robot.stop()
            if hw.imu and hw.imu.state.calibrated:
                save_map()
            for device in (hw.camera, hw.tof, hw.imu):
                if device:
                    try:
                        device.stop()
                    except Exception:
                        log.exception("error stopping %s", device)
            hw.motors.close()

    app = FastAPI(lifespan=lifespan)
    app.state.robot = robot
    app.state.hub = hub

    @app.websocket("/ws")
    async def websocket(ws: WebSocket):
        await ws.accept()
        await ws.send_text(
            json.dumps(
                {
                    "type": "hello",
                    "config": {
                        "camera_size": cfg.camera_size,
                        "tof_fov_in_camera": cfg.tof_fov_in_camera,
                        "tof_geometry": {
                            "height_m": cfg.tof_height_m,
                            "pitch_deg": cfg.tof_pitch_deg,
                            "fov_deg": cfg.tof_hfov_deg,
                            "floor_tolerance_m": cfg.floor_tolerance_m,
                        },
                        "command_timeout_s": cfg.command_timeout_s,
                        "max_power": cfg.max_power,
                    },
                }
            )
        )
        client = Client(ws)
        client.push(mapper.message(imu_heading()))
        client.push(graph.message)
        hub.clients.add(client)
        sender = asyncio.create_task(client.send_loop())
        log.info("client connected (%d)", len(hub.clients))
        try:
            while True:
                # Outside the inner try: once the connection is closed this
                # raises every time, it must end the loop.
                text = await ws.receive_text()
                if goals["owner"] is client:
                    robot.heartbeat()
                try:
                    msg = json.loads(text)
                    kind = msg.get("type")
                    if kind == "drive":
                        robot.drive(float(msg.get("speed", 0)), float(msg.get("turn", 0)))
                    elif kind == "stop":
                        robot.stop()
                    elif kind == "turn" and hw.imu:
                        # Relative angle, degrees, counter-clockwise positive.
                        heading = hw.imu.state.heading
                        start_goal(Turn(target=heading + float(msg["angle"])), client)
                    elif kind == "straight" and hw.imu:
                        # Metres, negative = backward; holds the current heading.
                        distance = max(-1.0, min(1.0, float(msg["distance"])))
                        start_goal(Straight(distance, hw.imu.state.heading), client)
                    elif kind == "scan" and hw.imu:
                        h0 = hw.imu.state.heading
                        stops = [h0 + a for a in cfg.scan_offsets_deg]
                        start_goal(Scan(stops, final=h0), client)
                    elif kind == "goto" and hw.imu:
                        goal = (float(msg["x"]), float(msg["y"]))
                        if not mapper.localized:
                            client.push({"type": "route", "path": [], "status": "not located on the map"})
                            continue
                        pose = mapper.pose(hw.imu.state.heading)
                        t0 = time.monotonic()
                        plan = await asyncio.get_running_loop().run_in_executor(
                            None, plan_path, mapper, (pose.x, pose.y), goal)
                        log.info("planned in %.0f ms: %s", (time.monotonic() - t0) * 1000,
                                 plan if isinstance(plan, str) else f"{plan.length:.2f} m")
                        if isinstance(plan, str):
                            client.push({"type": "route", "path": [], "status": plan})
                            continue
                        start_goal(Route(mapper, list(plan.waypoints), cfg), client)
                        hub.publish({"type": "route", "status": "driving",
                                     "length": round(plan.length, 2),
                                     "path": [[pose.x, pose.y]] + [list(w) for w in plan.waypoints]})
                    elif kind == "map_reset":
                        robot.stop()  # a goal would go on with the old coordinates
                        mapper.reset()
                        clear_graph()
                        save_map()
                        hub.publish(mapper.message(imu_heading()))
                    elif kind == "reset_heading" and hw.imu:
                        robot.stop()  # a goal would go on with the old heading
                        mapper.heading_zeroed(hw.imu.state.heading)
                        hw.imu.reset_heading()
                        clear_graph()
                    elif kind == "record_start":
                        recorder.start(str(msg.get("name", "run")))
                    elif kind == "record_stop" and recorder.recording:
                        client.push({"type": "record_saved", **recorder.stop()})
                except (ValueError, TypeError, AttributeError, KeyError, RuntimeError):
                    log.warning("ignoring malformed message")
        except (WebSocketDisconnect, RuntimeError):
            pass  # RuntimeError: a failed send already closed the connection
        finally:
            hub.clients.discard(client)
            sender.cancel()
            robot.stop()
            log.info("client disconnected (%d)", len(hub.clients))

    app.mount("/", StaticFiles(directory=WEB_DIR, html=True), name="web")
    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Robot web server")
    parser.add_argument("--sim", action="store_true", help="simulated hardware")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--max-power", type=float, help="wheel power cap, 0..1")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    cfg = Config()
    if args.max_power is not None:
        cfg.max_power = max(0.0, min(1.0, args.max_power))

    import uvicorn

    app = create_app(cfg, create_hardware(cfg, sim=args.sim))
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
