"""Web dieu khien robot atlas_c3: http://<ip-robot>:8080

ros2 run c3_web server          (systemd: atlas-web.service tu chay khi khoi dong)
Che do: off | manual (de + lidar) | mapping (+ slam_toolbox) | navigation (+ Nav2 tren 1 ban do)
"""
import asyncio
import base64
import io
import json
import logging
import math
import os
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import psutil
import rclpy
from aiohttp import web, WSMsgType
from ament_index_python.packages import get_package_share_directory
from PIL import Image
from rclpy.executors import MultiThreadedExecutor

from . import store
from .procman import Proc
from .ros_bridge import RosBridge

log = logging.getLogger("atlas_web")
PORT = int(os.environ.get("ATLAS_WEB_PORT", "8080"))
WEB_DIR = Path(get_package_share_directory("c3_web")) / "web"
MODES = ("off", "manual", "mapping", "navigation")


def encode_map(m):
    """OccupancyGrid -> PNG RGBA (chua biet: trong suot; trong: xam toi; vat can: sang)."""
    w, h = m.info.width, m.info.height
    v = np.asarray(m.data, dtype=np.int8).reshape(h, w).astype(np.int16)
    rgba = np.zeros((h, w, 4), np.uint8)
    known = v >= 0
    t = np.clip((v - 25) / 40.0, 0.0, 1.0)[..., None]          # 0..25 trong, 65..100 vat can
    free, occ = np.array([39, 48, 61], float), np.array([230, 237, 245], float)
    rgba[..., :3] = (free * (1 - t) + occ * t).astype(np.uint8)
    rgba[..., 3] = np.where(known, 255, 0)
    buf = io.BytesIO()
    Image.fromarray(np.flipud(rgba), "RGBA").save(buf, "PNG", optimize=False)
    o = m.info.origin.position
    return {"t": "map", "w": w, "h": h, "res": m.info.resolution, "ox": o.x, "oy": o.y,
            "png": base64.b64encode(buf.getvalue()).decode()}


class App:
    def __init__(self):
        store.init()
        self.settings = store.load_settings()
        rclpy.init()
        self.bridge = RosBridge(lambda: self.settings)
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.bridge)
        threading.Thread(target=self.executor.spin, daemon=True).start()

        self.robot = Proc("robot")     # de + lidar
        self.stack = Proc("stack")     # slam hoac nav2
        self.mode = "off"
        self.current_map = None
        self.busy = False
        self.mode_msg = ""
        self.mode_lock = asyncio.Lock()
        self.clients = set()
        self.map_cache = None
        self.map_sent_version = -1
        self.plan_sent_version = -1
        self.last_pose_save = 0.0
        self.init_pose_task = None

    # ---------------- che do ----------------
    def _robot_cmd(self):
        r = self.settings["robot"]
        return ["ros2", "launch", "c3_bringup", "robot.launch.py",
                f"controllers_file:={store.gen_controllers_yaml(self.settings)}",
                f"port:={r['esp32_port']}", f"lidar_port:={r['lidar_port']}"]

    async def _ensure_robot(self):
        if self.robot.alive and time.time() - self.bridge.rates["joint_states"].last < 2.0:
            return
        if not self.robot.alive:
            self.mode_msg = "Đang khởi động đế robot + lidar..."
            self.robot.start(self._robot_cmd())
        t_end = time.time() + 25
        while time.time() < t_end:
            if not self.robot.alive:
                raise RuntimeError("Đế robot không chạy được (xem Nhật ký: ESP32/lidar có cắm không?)")
            if time.time() - self.bridge.rates["joint_states"].last < 1.0:
                await asyncio.sleep(2.0)    # cho EKF + TF odom
                return
            await asyncio.sleep(0.5)
        if self.bridge.count_publishers("/joint_states") > 0:
            await self._self_restart("Đế có phát /joint_states nhưng web không nhận được")
        raise RuntimeError("Hết thời gian chờ /joint_states từ ESP32 (kiểm tra dây USB / nguồn ESP32)")

    async def _self_restart(self, why):
        """Loi DDS phia web (de van chay, web khong nhan du lieu): tat gon roi thoat ma 3,
        systemd (Restart=on-failure) khoi dong lai web voi ket noi DDS moi."""
        log.error("%s -> tu khoi dong lai web", why)
        await self._broadcast({"t": "toast", "level": "error", "text": why + ", web tự khởi động lại..."})
        self.bridge.cancel_all(None)
        await asyncio.to_thread(self.stack.stop)
        await asyncio.to_thread(self.robot.stop)
        os._exit(3)

    async def watchdog(self):
        """Moi 2 s: de chay > 30 s, dang co publisher /joint_states ma 10 s khong nhan duoc gi -> tu khoi dong lai."""
        while True:
            await asyncio.sleep(2.0)
            if (self.mode == "off" or self.busy or not self.robot.alive or self.robot.started is None
                    or time.time() - self.robot.started < 30):
                continue
            if (time.time() - self.bridge.rates["joint_states"].last > 10
                    and self.bridge.count_publishers("/joint_states") > 0):
                await self._self_restart("Web mất dữ liệu từ đế quá 10 giây")

    async def set_mode(self, mode, map_name=None):
        if mode not in MODES:
            raise ValueError(f"Chế độ không hợp lệ: {mode}")
        if mode == "navigation":
            map_name = map_name or self.settings["system"]["default_map"]
            if not store.map_yaml(map_name).exists():
                raise ValueError(f"Không có bản đồ '{map_name}'")
        async with self.mode_lock:
            self.busy = True
            try:
                self.bridge.cancel_all(None)
                if self.stack.alive:
                    self.mode_msg = "Đang tắt chế độ cũ..."
                    await asyncio.to_thread(self.stack.stop)
                self.bridge.reset_nav_state()
                self.bridge.clear_tf()          # bo TF map->odom cu cua che do truoc
                self.map_cache, self.map_sent_version = None, -1
                await self._broadcast({"t": "map_clear"})
                self.current_map = None
                if mode == "off":
                    await asyncio.to_thread(self.robot.stop)
                    self.mode = "off"
                    return
                self.mode = "manual"
                await self._ensure_robot()
                if mode == "mapping":
                    self.mode_msg = "Đang bật slam_toolbox..."
                    self.stack.start(["ros2", "launch", "c3_bringup", "slam.launch.py"])
                elif mode == "navigation":
                    self.mode_msg = f"Đang bật Nav2 với bản đồ {map_name}..."
                    self.stack.start(["ros2", "launch", "c3_bringup", "nav2.launch.py",
                                      f"map:={store.map_yaml(map_name)}",
                                      f"params_file:={store.gen_nav2_yaml(self.settings)}"])
                    self.current_map = map_name
                    if self.settings["system"]["auto_initial_pose"]:
                        self.init_pose_task = asyncio.create_task(self._auto_initial_pose(map_name))
                self.mode = mode
            finally:
                self.busy = False
                self.mode_msg = ""

    async def restart_robot(self):
        prev, prev_map = self.mode, self.current_map
        await self.set_mode("off")
        await self.set_mode(prev if prev != "off" else "manual", prev_map)

    async def _auto_initial_pose(self, map_name):
        lp = store.load_last_pose()
        if not lp or lp.get("map") != map_name:
            return
        t_end = time.time() + 60
        while time.time() < t_end and self.mode == "navigation" and self.current_map == map_name:
            if self.bridge.localized():
                return
            if "amcl" in self.bridge.get_node_names():
                self.bridge.set_initial_pose(lp["x"], lp["y"], lp["yaw"])
            await asyncio.sleep(2.0)

    # ---------------- WebSocket ----------------
    async def _broadcast(self, msg):
        if not self.clients:
            return
        data = json.dumps(msg)
        for ws in list(self.clients):
            try:
                await ws.send_str(data)
            except (ConnectionResetError, RuntimeError):
                self.clients.discard(ws)

    def state_msg(self):
        frame, pose = self.bridge.robot_pose()
        with self.bridge.lock:
            nav = dict(self.bridge.nav)
        return {"t": "state", "mode": self.mode, "busy": self.busy, "mode_msg": self.mode_msg,
                "map": self.current_map, "frame": frame,
                "pose": [round(v, 3) for v in pose] if pose else None,
                "localized": self.bridge.localized() if self.mode == "navigation" else None,
                "nav": nav, "twist": [round(v, 3) for v in self.bridge.odom_twist],
                "procs": {"robot": self.robot.alive, "stack": self.stack.alive},
                "teleop": self.settings["teleop"]}

    def status_msg(self):
        temps = psutil.sensors_temperatures() if hasattr(psutil, "sensors_temperatures") else {}
        cpu_t = max((t.current for v in temps.values() for t in v), default=None)
        vm = psutil.virtual_memory()
        return {"t": "status", **self.bridge.status(),
                "sys": {"cpu": psutil.cpu_percent(), "mem": vm.percent, "temp": cpu_t,
                        "load": [round(x, 2) for x in os.getloadavg()]},
                "devices": {p: os.path.exists(p) for p in (self.settings["robot"]["esp32_port"],
                                                           self.settings["robot"]["lidar_port"])},
                "procs": {"robot": self.robot.info(), "stack": self.stack.info()}}

    async def pump(self):
        """Gui du lieu dinh ky toi moi trinh duyet."""
        i = 0
        while True:
            await asyncio.sleep(0.1)
            i += 1
            if not self.clients:
                continue
            try:
                await self._broadcast(self.state_msg())
                if i % 2 == 0:
                    frame, pts = self.bridge.scan_points()
                    await self._broadcast({"t": "scan", "frame": frame, "pts": pts})
                if i % 5 == 0:
                    with self.bridge.lock:
                        pv, plan = self.bridge.plan_version, list(self.bridge.plan)
                    if pv != self.plan_sent_version:
                        self.plan_sent_version = pv
                        await self._broadcast({"t": "plan", "pts": plan})
                if i % 10 == 0:
                    await self._send_map_if_changed()
                    await self._broadcast(self.status_msg())
                    self._save_pose()
            except Exception:  # noqa: BLE001
                log.exception("pump")

    async def _send_map_if_changed(self):
        with self.bridge.lock:
            m, ver = self.bridge.map_msg, self.bridge.map_version
        if m is None or ver == self.map_sent_version or self.mode in ("off", "manual"):
            return
        self.map_sent_version = ver
        self.map_cache = await asyncio.to_thread(encode_map, m)
        await self._broadcast(self.map_cache)

    def _save_pose(self):
        if self.mode != "navigation" or time.time() - self.last_pose_save < 2.0 or not self.bridge.localized():
            return
        frame, p = self.bridge.robot_pose()
        if frame == "map" and p:
            store.save_last_pose(self.current_map, *p)
            self.last_pose_save = time.time()

    async def ws_handler(self, request):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        self.clients.add(ws)
        if self.map_cache:
            await ws.send_str(json.dumps(self.map_cache))
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    d = json.loads(msg.data)
                except ValueError:
                    continue
                if d.get("t") == "cmd":
                    self.bridge.set_teleop(d.get("vx", 0), d.get("vy", 0), d.get("wz", 0))
        finally:
            self.clients.discard(ws)
            self.bridge.set_teleop(0, 0, 0)
        return ws


# ---------------- REST ----------------
def ok(**kw):
    return web.json_response({"ok": True, **kw})


def api(fn):
    async def wrap(request):
        try:
            return await fn(request)
        except (ValueError, RuntimeError, FileNotFoundError, KeyError) as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)
    return wrap


def build(app_obj):
    A = app_obj
    r = web.RouteTableDef()

    async def body(req):
        try:
            return await req.json()
        except ValueError:
            return {}

    @r.get("/")
    async def index(req):
        return web.FileResponse(WEB_DIR / "index.html", headers={"Cache-Control": "no-cache"})

    @r.get("/ws")
    async def ws(req):
        return await A.ws_handler(req)

    @r.get("/api/settings")
    @api
    async def get_settings(req):
        return ok(settings=A.settings, defaults=store.DEFAULT_SETTINGS,
                  limits={f"{s}.{k}": v for (s, k), v in store.LIMITS.items()})

    @r.post("/api/settings")
    @api
    async def post_settings(req):
        old = A.settings
        A.settings = store.save_settings(await body(req))
        notes = []
        if A.settings["robot"] != old["robot"]:
            notes.append("Thông số robot / cổng serial: bấm 'Khởi động lại đế + lidar' (tab Trạng thái) để áp dụng")
        if A.settings["nav"] != old["nav"] and A.mode == "navigation":
            n = A.settings["nav"]
            errs = await asyncio.to_thread(A.bridge.set_params, "controller_server", {
                "FollowPath.max_vel_x": n["max_vel_x"], "FollowPath.max_vel_y": n["max_vel_y"],
                "FollowPath.min_vel_y": -n["max_vel_y"], "FollowPath.max_vel_theta": n["max_vel_theta"],
                "FollowPath.max_speed_xy": max(n["max_vel_x"], n["max_vel_y"])})
            errs += await asyncio.to_thread(A.bridge.set_params, "velocity_smoother", {
                "max_velocity": [n["max_vel_x"], n["max_vel_y"], n["max_vel_theta"]],
                "min_velocity": [-n["max_vel_x"], -n["max_vel_y"], -n["max_vel_theta"]]})
            notes.append("Tốc độ dẫn đường đã áp dụng ngay" if not errs else "Lỗi áp dụng: " + "; ".join(errs))
            notes.append("Vùng đệm vật cản / sai số đích: áp dụng khi bật lại chế độ dẫn đường")
        return ok(settings=A.settings, notes=notes)

    @r.post("/api/mode")
    @api
    async def post_mode(req):
        d = await body(req)
        if A.busy:
            raise RuntimeError("Đang chuyển chế độ, đợi chút")
        asyncio.create_task(_mode_task(A, d.get("mode"), d.get("map")))
        return ok()

    @r.post("/api/robot/restart")
    @api
    async def restart(req):
        if A.busy:
            raise RuntimeError("Đang chuyển chế độ, đợi chút")
        asyncio.create_task(_guard(A, A.restart_robot()))
        return ok()

    @r.post("/api/initialpose")
    @api
    async def initialpose(req):
        d = await body(req)
        if A.mode != "navigation":
            raise RuntimeError("Chỉ dùng ở chế độ dẫn đường")
        A.bridge.set_initial_pose(d["x"], d["y"], d["yaw"])
        return ok()

    @r.post("/api/goal")
    @api
    async def goal(req):
        d = await body(req)
        if A.mode != "navigation":
            raise RuntimeError("Chỉ dùng ở chế độ dẫn đường")
        if not A.bridge.localized():
            raise RuntimeError("Robot chưa biết vị trí: đặt vị trí ban đầu trước")
        await asyncio.to_thread(A.bridge.send_goal, d["x"], d["y"], d["yaw"])
        return ok()

    @r.post("/api/cancel")
    @api
    async def cancel(req):
        A.bridge.cancel_all("Đã hủy")
        return ok()

    @r.post("/api/estop")
    @api
    async def estop(req):
        A.bridge.estop()
        return ok()

    # ---- ban do ----
    @r.get("/api/maps")
    @api
    async def maps(req):
        return ok(maps=await asyncio.to_thread(store.list_maps),
                  default=A.settings["system"]["default_map"], current=A.current_map)

    @r.get("/api/maps/{name}/image.png")
    @api
    async def map_img(req):
        png = await asyncio.to_thread(store.map_png, req.match_info["name"])
        return web.Response(body=png, content_type="image/png", headers={"Cache-Control": "no-cache"})

    @r.post("/api/maps/save")
    @api
    async def map_save(req):
        d = await body(req)
        name = store.check_name(d.get("name", ""))
        if A.mode != "mapping":
            raise RuntimeError("Chỉ lưu được khi đang ở chế độ vẽ bản đồ")
        if store.map_yaml(name).exists() and not d.get("overwrite"):
            raise ValueError(f"Đã có bản đồ '{name}' (chọn ghi đè)")
        base = store.MAPS / name
        p = await asyncio.create_subprocess_exec(
            # --free 0.196: o "chua biet" (205) doc lai van la chua biet (mac dinh 0.25 bien no thanh "trong")
            "ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(base), "--free", "0.196", "--occ", "0.65",
            "--ros-args", "-p", "save_map_timeout:=10.0",
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        out, _ = await asyncio.wait_for(p.communicate(), 40)
        if p.returncode != 0 or not store.map_yaml(name).exists():
            raise RuntimeError("Lưu thất bại: " + out.decode(errors="replace")[-400:])
        return ok(name=name)

    @r.post("/api/maps/{name}/rename")
    @api
    async def map_rename(req):
        old, new = req.match_info["name"], (await body(req)).get("new", "")
        if old == A.current_map:
            raise RuntimeError("Bản đồ đang dùng để dẫn đường, chuyển chế độ trước")
        store.rename_map(old, new)
        if A.settings["system"]["default_map"] == old:
            A.settings = store.save_settings({"system": {"default_map": new}})
        return ok()

    @r.post("/api/maps/{name}/default")
    @api
    async def map_default(req):
        name = req.match_info["name"]
        if not store.map_yaml(name).exists():
            raise ValueError("Không có bản đồ này")
        A.settings = store.save_settings({"system": {"default_map": name}})
        return ok()

    @r.delete("/api/maps/{name}")
    @api
    async def map_delete(req):
        name = req.match_info["name"]
        if name == A.current_map:
            raise RuntimeError("Bản đồ đang dùng để dẫn đường, chuyển chế độ trước")
        store.delete_map(name)
        return ok()

    # ---- lo trinh ----
    @r.get("/api/routes/{map}")
    @api
    async def routes(req):
        return ok(routes=store.list_routes(req.match_info["map"]))

    @r.get("/api/routes/{map}/{name}")
    @api
    async def route_get(req):
        return ok(route=store.get_route(req.match_info["map"], req.match_info["name"]))

    @r.put("/api/routes/{map}/{name}")
    @api
    async def route_put(req):
        return ok(route=store.save_route(req.match_info["map"], req.match_info["name"], await body(req)))

    @r.delete("/api/routes/{map}/{name}")
    @api
    async def route_delete(req):
        store.delete_route(req.match_info["map"], req.match_info["name"])
        return ok()

    @r.post("/api/routes/{map}/{name}/run")
    @api
    async def route_run(req):
        m, name = req.match_info["map"], req.match_info["name"]
        if A.mode != "navigation" or A.current_map != m:
            raise RuntimeError(f"Cần ở chế độ dẫn đường với bản đồ '{m}'")
        if not A.bridge.localized():
            raise RuntimeError("Robot chưa biết vị trí: đặt vị trí ban đầu trước")
        rt = store.get_route(m, name)
        await asyncio.to_thread(A.bridge.set_params, "waypoint_follower",
                                {"wait_at_waypoint.waypoint_pause_duration": int(rt.get("pause_s", 0) * 1000)})
        await asyncio.to_thread(A.bridge.run_route, name, rt["waypoints"], rt.get("loop", False))
        return ok()

    # ---- nhat ky ----
    @r.get("/api/logs")
    @api
    async def logs(req):
        p = {"robot": A.robot, "stack": A.stack}[req.query.get("proc", "robot")]
        n = int(req.query.get("n", "200"))
        return ok(lines=list(p.log)[-n:], info=p.info())

    app = web.Application()
    app.add_routes(r)
    app.router.add_static("/static", WEB_DIR, append_version=False, follow_symlinks=True)

    async def on_start(_):
        asyncio.create_task(A.pump())
        asyncio.create_task(A.watchdog())
        if A.settings["system"]["autostart_base"]:
            asyncio.create_task(_mode_task(A, "manual", None))

    async def on_stop(_):
        for ws in list(A.clients):
            await ws.close()
        A.bridge.cancel_all(None)
        await asyncio.to_thread(A.stack.stop)
        await asyncio.to_thread(A.robot.stop)
        A.executor.shutdown()
        A.bridge.destroy_node()
        rclpy.try_shutdown()

    app.on_startup.append(on_start)
    app.on_shutdown.append(on_stop)
    return app


async def _guard(A, coro):
    try:
        await coro
    except Exception as e:  # noqa: BLE001
        log.error("Loi: %s", e)
        await A._broadcast({"t": "toast", "level": "error", "text": str(e)})


async def _mode_task(A, mode, map_name):
    await _guard(A, A.set_mode(mode, map_name))


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    A = App()
    log.info("Web: http://0.0.0.0:%d  (du lieu: %s)", PORT, store.DATA)
    web.run_app(build(A), host="0.0.0.0", port=PORT, print=None, access_log=None)


if __name__ == "__main__":
    main()
