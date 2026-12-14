"""FastAPI backend: the browser talks to this, never to the robot. One process, one Cell."""

from __future__ import annotations

import asyncio
import mimetypes
import json
import time
from pathlib import Path

from fastapi import Body, FastAPI, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from .config import Settings
from .lock import ControllerLock
from .robot import Refused, RobotService

STATIC = Path(__file__).parent / "static"
# Windows may map .js to text/plain from the registry; browsers refuse ES modules (remote.js, three.js) with it.
mimetypes.add_type("text/javascript", ".js")
mimetypes.add_type("application/xml", ".urdf")


def make_cell(settings: Settings):
    if settings.mock:
        import os

        from .fake_cell import FakeCell
        cell = FakeCell()
        cell.time_scale = float(os.environ.get("CELL_MOCK_TIME_SCALE", "1.0"))  # e.g. 0.3 for a quicker mock demo
        return cell
    if not settings.address or not settings.token:
        raise SystemExit("Set CELL_ADDRESS and CELL_TOKEN (env or .env), or run with CELL_MOCK=1.")
    from cell_api import Cell
    return Cell(settings.address, settings.token)


def create_app(settings: Settings | None = None, cell=None) -> FastAPI:
    settings = settings or Settings.from_env()
    cell = cell or make_cell(settings)
    robot = RobotService(settings, cell)
    lock = ControllerLock()
    app = FastAPI(title="C-06 Operator UI")
    app.state.robot, app.state.lock, app.state.cell = robot, lock, cell

    def err(status: int, text: str, code: str = "refused"):
        return JSONResponse({"ok": False, "error": text, "code": code}, status_code=status)

    def who(body: dict) -> tuple[str, str]:
        cid = str(body.get("client") or "")
        lock.seen(cid) if cid else None
        return cid, lock._names.get(cid, "unknown")

    def driver_action(body: dict, fn, need_ack: bool = False):
        cid, name = who(body)
        if settings.read_only:
            return err(403, robot.READ_ONLY_MSG, "read_only")
        if not lock.is_driver(cid):
            d = lock.driver_name
            return err(403, f"View only: {d} is driving." if d else "Take control first.", "not_driver")
        if need_ack and not lock.has_ack(cid):
            return err(428, "Confirm a person is at the e-stop.", "need_ack")
        try:
            res = fn(name)
            return {"ok": True, "result": res}
        except Refused as e:
            return err(409, str(e))

    def local_action(body: dict, fn):
        """Changes only this UI's own files: driver only when someone can drive; in monitor mode anyone."""
        if not settings.read_only:
            return driver_action(body, fn)
        try:
            return {"ok": True, "result": fn(who(body)[1])}
        except Refused as e:
            return err(409, str(e))

    # ---------------------------------------------------------------- pages
    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.middleware("http")
    async def no_cache_ui(request, call_next):
        # The UI changes often during the hackathon: never let a browser run a stale copy.
        resp = await call_next(request)
        if request.url.path == "/" or request.url.path.startswith("/static"):
            resp.headers["Cache-Control"] = "no-cache"
        return resp

    # ---------------------------------------------------------------- status
    def full_status(cid: str | None) -> dict:
        st = robot.status()
        st["lock"] = lock.info(cid)
        st["viewers"] = lock.viewers()
        return st

    @app.get("/api/status")
    def status(client: str | None = None):
        return full_status(client)

    @app.websocket("/ws")
    async def ws(websocket: WebSocket, client: str = Query(""), name: str = Query("")):
        await websocket.accept()
        lock.seen(client, name or None)

        async def reader():
            while True:
                msg = await websocket.receive_text()
                try:
                    data = json.loads(msg)
                except ValueError:
                    continue
                lock.seen(client, data.get("name") or None)

        task = asyncio.create_task(reader())
        try:
            while not task.done():
                await websocket.send_text(json.dumps(full_status(client), default=str))
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            task.cancel()

    # ---------------------------------------------------------------- control lock
    @app.post("/api/control/take")
    def take(body: dict = Body(...)):
        cid = str(body.get("client") or "")
        name = str(body.get("name") or "operator")[:30]
        if not cid:
            return err(400, "Missing client id.")
        if settings.read_only:
            return err(403, robot.READ_ONLY_MSG, "read_only")
        ok, text = lock.take(cid, name, bool(body.get("force")))
        if not ok:
            return err(409, text, "locked")
        robot.log(name, "take control", text)
        return {"ok": True, "result": text}

    @app.post("/api/control/release")
    def release(body: dict = Body(...)):
        cid, name = who(body)
        if lock.release(cid):
            robot.log(name, "release control", "ok")
        return {"ok": True}

    @app.post("/api/ack")
    def ack(body: dict = Body(...)):
        cid, name = who(body)
        lock.ack_estop(cid)
        robot.log(name, "confirmed person at e-stop", "ok")
        return {"ok": True}

    # ---------------------------------------------------------------- STOP: never locked
    @app.post("/api/stop")
    def stop(body: dict = Body(default={})):
        _, name = who(body)
        try:
            return {"ok": True, "result": robot.stop(name)}
        except Refused as e:
            return err(503, str(e), "stop_failed")

    # ---------------------------------------------------------------- driver actions
    @app.post("/api/recover")
    def recover(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.recover(n), need_ack=True)

    @app.post("/api/enable")
    def enable(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.enable(n, bool(body.get("on", True))), need_ack=True)

    @app.post("/api/freedrive")
    def freedrive(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.freedrive(n, bool(body.get("on"))), need_ack=True)

    @app.post("/api/jog")
    def jog(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.jog(n, str(body.get("axis")), float(body.get("step", 0)),
                                                       body.get("speed")), need_ack=True)

    @app.post("/api/gripper")
    def gripper(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.gripper(n, str(body.get("action")), body.get("width_mm"),
                                                           body.get("force_n")), need_ack=True)

    @app.post("/api/zfloor")
    def zfloor(body: dict = Body(...)):
        if body.get("action") == "clear":
            return driver_action(body, lambda n: robot.clear_z_floor(n))
        return driver_action(body, lambda n: robot.set_z_floor_here(n, float(body.get("margin_mm", 0))))

    @app.post("/api/force/zero")
    def force_zero(body: dict = Body(...)):
        if not settings.read_only:
            return driver_action(body, lambda n: robot.zero_force(n))
        try:  # sends nothing to the robot: allowed while only watching
            return {"ok": True, "result": robot.zero_force(who(body)[1])}
        except Refused as e:
            return err(409, str(e))

    @app.post("/api/remote/check")
    def remote_check(body: dict = Body(...)):
        # preview only: moves nothing, allowed for everyone (also viewers and monitor mode)
        return {"ok": True, "result": robot.check_target(body.get("pose"))}

    @app.post("/api/remote/go")
    def remote_go(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.move_to_target(n, body.get("pose"), body.get("speed")), need_ack=True)

    @app.post("/api/fingertip/zero")
    def fingertip_zero(body: dict = Body(...)):
        # sends nothing to the robot: allowed in monitor mode too
        if not settings.read_only and not lock.is_driver(str(body.get("client") or "")):
            return driver_action(body, lambda n: robot.zero_fingertip(n))
        try:
            return {"ok": True, "result": robot.zero_fingertip(who(body)[1])}
        except Refused as e:
            return err(409, str(e))

    @app.post("/api/fingertip/flip")
    def fingertip_flip(body: dict = Body(...)):
        # sends nothing to the robot: allowed in monitor mode too
        if not settings.read_only and not lock.is_driver(str(body.get("client") or "")):
            return driver_action(body, lambda n: robot.flip_fingertip(n))
        return {"ok": True, "result": robot.flip_fingertip(who(body)[1])}

    @app.post("/api/fingertip/calibrate")
    def fingertip_calibrate(body: dict = Body(...)):
        # blocks ~3 s while someone pulls the cable by hand; sends nothing to the robot
        if not settings.read_only and not lock.is_driver(str(body.get("client") or "")):
            return driver_action(body, lambda n: robot.calibrate_fingertip(n))
        try:
            return {"ok": True, "result": robot.calibrate_fingertip(who(body)[1])}
        except Refused as e:
            return err(409, str(e))

    @app.post("/api/force/pplimits")
    def force_pp_limits(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.set_pp_limits(n, body.get("push"), body.get("pull")))

    @app.get("/api/force/history")
    def force_history(since: float = 0.0, rec: str = ""):
        h = robot.history
        rows = h.load(rec) if rec else h.since(since)
        return {"ok": True, "rows": rows, "recordings": h.recordings(), "recording": h.rec_status()}

    @app.get("/api/force/history.csv")
    def force_history_csv(rec: str):
        p = robot.history.path(rec)
        if not p:
            return err(404, "No such recording.")
        return FileResponse(p, media_type="text/csv", filename=p.name)

    # recordings change only this UI's own files: like the vision setup (driver, or anyone in monitor mode)
    @app.post("/api/force/rec/start")
    def force_rec_start(body: dict = Body(...)):
        return local_action(body, lambda n: robot.history_start(n))

    @app.post("/api/force/rec/stop")
    def force_rec_stop(body: dict = Body(...)):
        return local_action(body, lambda n: robot.history_stop(n))

    @app.post("/api/force/rec/delete")
    def force_rec_delete(body: dict = Body(...)):
        return local_action(body, lambda n: robot.history_delete(n, str(body.get("id", ""))))

    @app.post("/api/force/limit")
    def force_limit(body: dict = Body(...)):
        try:
            newton = float(body.get("limit_n"))
        except (TypeError, ValueError):
            return err(400, "Give the limit in N.")
        return driver_action(body, lambda n: robot.set_force_limit(n, str(body.get("step")), newton))

    # ---------------------------------------------------------------- poses (Teach)
    @app.post("/api/poses/save")
    def pose_save(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.save_pose(n, str(body.get("name", "")).strip()))

    @app.post("/api/poses/delete")
    def pose_delete(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.delete_pose(n, str(body.get("name", ""))))

    @app.get("/api/poses/preview")
    def pose_preview(name: str):
        try:
            return {"ok": True, "result": robot.pose_preview(name)}
        except Refused as e:
            return err(404, str(e))

    @app.post("/api/poses/goto")
    def pose_goto(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.go_to_pose(n, str(body.get("name", "")), body.get("speed")),
                             need_ack=True)

    # ---------------------------------------------------------------- skills
    @app.post("/api/skills/run")
    def skills_run(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.run_skill(n, str(body.get("kind")), body.get("end"), body.get("step")),
                             need_ack=True)

    @app.post("/api/mission/start")
    def mission_start(body: dict = Body(...)):
        order = [str(e) for e in body.get("order") or ["A", "B"]]
        return driver_action(body, lambda n: robot.mission_start(n, order, bool(body.get("step_mode"))), need_ack=True)

    @app.post("/api/mission/decide")
    def mission_decide(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.mission_decide(n, str(body.get("what"))), need_ack=True)

    @app.post("/api/skills/pickup")
    def skills_pickup(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.set_pickup(n, str(body.get("end")), bool(body.get("model"))))

    # ---------------------------------------------------------------- recording + teleop
    @app.post("/api/record/start")
    def record_start(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.record_start(n, str(body.get("task") or "")))

    @app.post("/api/record/stop")
    def record_stop(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.record_stop(n, str(body.get("outcome") or "success")))

    @app.post("/api/jog/start")
    def jog_start(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.jog_start(n, body.get("gripper_force")), need_ack=True)

    @app.post("/api/jog/stop")
    def jog_stop(body: dict = Body(...)):
        if settings.read_only:
            return err(403, robot.READ_ONLY_MSG, "read_only")
        # like STOP, stopping teleop is allowed for everyone
        _, name = who(body)
        try:
            return {"ok": True, "result": robot.jog_stop(name)}
        except Refused as e:
            return err(409, str(e))

    # ---------------------------------------------------------------- tries (Log)
    @app.post("/api/tries/start")
    def try_start(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.try_start(n, str(body.get("label") or "manual")))

    @app.post("/api/tries/step")
    def try_step(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.try_step(n, str(body.get("step", ""))))

    @app.post("/api/tries/end")
    def try_end(body: dict = Body(...)):
        return driver_action(body, lambda n: robot.try_end(n, bool(body.get("success")), str(body.get("note") or "")))

    # ---------------------------------------------------------------- cameras
    @app.get("/api/camera/{cam}.jpg")
    def camera(cam: str):
        jpg = robot.camera_jpg(cam)
        if not jpg:
            return Response(status_code=204)
        return Response(jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.post("/api/snapshot")
    def snapshot(body: dict = Body(...)):
        _, name = who(body)
        try:
            return {"ok": True, "result": robot.snapshot(name, str(body.get("cam")))}
        except Refused as e:
            return err(409, str(e))

    # ---------------------------------------------------------------- port vision (sends nothing to the robot)
    @app.post("/api/vision/teach")
    def vision_teach(body: dict = Body(...)):
        return local_action(body, lambda n: robot.vision_teach(n, str(body.get("name", "")), body.get("u"), body.get("v")))

    @app.post("/api/vision/forget")
    def vision_forget(body: dict = Body(...)):
        return local_action(body, lambda n: robot.vision_delete(n, str(body.get("name", ""))))

    @app.post("/api/vision/point")
    def vision_point(body: dict = Body(...)):
        return local_action(body, lambda n: robot.vision_add_point(n, body.get("u"), body.get("v")))

    @app.post("/api/vision/clear")
    def vision_clear(body: dict = Body(...)):
        return local_action(body, lambda n: robot.vision_clear(n))

    # ---------------------------------------------------------------- mock only
    @app.post("/api/mock/inject")
    def inject(body: dict = Body(...)):
        if not settings.mock:
            return err(404, "Only in mock mode.")
        cell.inject(str(body.get("fault")))
        robot.log("mock", f"inject {body.get('fault')}", "ok")
        return {"ok": True}

    @app.post("/api/mock/seed")
    def seed(body: dict = Body(default={})):
        if not settings.mock:
            return err(404, "Only in mock mode.")
        from .fake_cell import seed_demo
        names = seed_demo(cell, robot.poses)
        robot.log("mock", "seed demo poses + ports", ", ".join(names))
        return {"ok": True, "result": names}

    app.router.on_shutdown.append(robot.shutdown)
    return app
