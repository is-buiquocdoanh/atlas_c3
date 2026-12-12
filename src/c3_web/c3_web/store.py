"""Luu tru cua web: cai dat, ban do, lo trinh, vi tri cuoi. Thu muc du lieu: ~/atlas_data (ATLAS_DATA)."""
import copy
import io
import json
import os
import re
import shutil
import time
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from PIL import Image

DATA = Path(os.environ.get("ATLAS_DATA", Path.home() / "atlas_data"))
MAPS = DATA / "maps"
ROUTES = DATA / "routes"
GEN = DATA / "generated"
SETTINGS_FILE = DATA / "settings.json"
LAST_POSE_FILE = DATA / "last_pose.json"

NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,40}$")

DEFAULT_SETTINGS = {
    "teleop": {"max_linear": 0.3, "max_angular": 0.8},
    "nav": {
        "max_vel_x": 0.3, "max_vel_y": 0.3, "max_vel_theta": 0.8,
        "inflation_radius": 0.35, "xy_goal_tolerance": 0.10, "yaw_goal_tolerance": 0.15,
    },
    "robot": {
        "wheel_radius": 0.0331, "lx_plus_ly": 0.2765,
        "esp32_port": "/dev/esp32", "lidar_port": "/dev/ydlidar",
    },
    "system": {"default_map": "map1", "autostart_base": True, "auto_initial_pose": False},
}

# Gioi han hop le cho tung thong so (min, max)
LIMITS = {
    ("teleop", "max_linear"): (0.05, 0.6), ("teleop", "max_angular"): (0.1, 2.0),
    ("nav", "max_vel_x"): (0.05, 0.6), ("nav", "max_vel_y"): (0.0, 0.6), ("nav", "max_vel_theta"): (0.1, 2.0),
    ("nav", "inflation_radius"): (0.2, 1.0), ("nav", "xy_goal_tolerance"): (0.03, 0.5),
    ("nav", "yaw_goal_tolerance"): (0.05, 1.0),
    ("robot", "wheel_radius"): (0.02, 0.06), ("robot", "lx_plus_ly"): (0.15, 0.5),
}


def check_name(name):
    if not isinstance(name, str) or not NAME_RE.match(name):
        raise ValueError("Tên chỉ gồm chữ không dấu, số, '_' hoặc '-' (tối đa 40 ký tự)")
    return name


def init():
    for d in (MAPS, ROUTES, GEN):
        d.mkdir(parents=True, exist_ok=True)
    if not any(MAPS.glob("*.yaml")):
        src = Path(get_package_share_directory("c3_bringup")) / "maps"
        for f in src.glob("*"):
            if f.suffix in (".yaml", ".pgm"):
                shutil.copy2(f, MAPS / f.name)


# ---------------- Cai dat ----------------
def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if k in out and isinstance(out[k], dict) and isinstance(v, dict):
            out[k] = _merge(out[k], v)
        elif k in out:
            out[k] = v
    return out


def load_settings():
    try:
        saved = json.loads(SETTINGS_FILE.read_text())
    except (OSError, ValueError):
        saved = {}
    return _merge(DEFAULT_SETTINGS, saved)


def save_settings(new):
    s = _merge(load_settings(), new)
    for (sec, key), (lo, hi) in LIMITS.items():
        v = float(s[sec][key])
        if not lo <= v <= hi:
            raise ValueError(f"{sec}.{key} = {v} nằm ngoài khoảng [{lo}, {hi}]")
        s[sec][key] = v
    for k in ("autostart_base", "auto_initial_pose"):
        s["system"][k] = bool(s["system"][k])
    SETTINGS_FILE.write_text(json.dumps(s, indent=2, ensure_ascii=False))
    return s


def gen_controllers_yaml(s):
    src = Path(get_package_share_directory("c3_bringup")) / "config" / "controllers.yaml"
    d = yaml.safe_load(src.read_text())
    kin = d["mecanum_drive_controller"]["ros__parameters"]["kinematics"]
    kin["wheels_radius"] = float(s["robot"]["wheel_radius"])
    kin["sum_of_robot_center_projection_on_X_Y_axis"] = float(s["robot"]["lx_plus_ly"])
    out = GEN / "controllers.yaml"
    out.write_text(yaml.safe_dump(d, sort_keys=False))
    return str(out)


def gen_nav2_yaml(s):
    src = Path(get_package_share_directory("c3_bringup")) / "config" / "nav2_params.yaml"
    d = yaml.safe_load(src.read_text())
    n = s["nav"]
    cs = d["controller_server"]["ros__parameters"]
    fp = cs["FollowPath"]
    fp["max_vel_x"] = n["max_vel_x"]
    fp["min_vel_x"] = -min(0.15, n["max_vel_x"])
    fp["max_vel_y"] = n["max_vel_y"]
    fp["min_vel_y"] = -n["max_vel_y"]
    fp["max_vel_theta"] = n["max_vel_theta"]
    fp["max_speed_xy"] = max(n["max_vel_x"], n["max_vel_y"])
    fp["xy_goal_tolerance"] = n["xy_goal_tolerance"]
    cs["general_goal_checker"]["xy_goal_tolerance"] = n["xy_goal_tolerance"]
    cs["general_goal_checker"]["yaw_goal_tolerance"] = n["yaw_goal_tolerance"]
    vs = d["velocity_smoother"]["ros__parameters"]
    vs["max_velocity"] = [n["max_vel_x"], n["max_vel_y"], n["max_vel_theta"]]
    vs["min_velocity"] = [-n["max_vel_x"], -n["max_vel_y"], -n["max_vel_theta"]]
    for c in ("local_costmap", "global_costmap"):
        d[c][c]["ros__parameters"]["inflation_layer"]["inflation_radius"] = n["inflation_radius"]
    out = GEN / "nav2_params.yaml"
    out.write_text(yaml.safe_dump(d, sort_keys=False))
    return str(out)


# ---------------- Ban do ----------------
def map_yaml(name):
    return MAPS / f"{check_name(name)}.yaml"


def _map_image(name):
    y = map_yaml(name)
    meta = yaml.safe_load(y.read_text())
    img = Path(meta["image"])
    return meta, (img if img.is_absolute() else y.parent / img)


def list_maps():
    out = []
    for y in sorted(MAPS.glob("*.yaml")):
        name = y.stem
        if not NAME_RE.match(name):
            continue
        try:
            meta, img = _map_image(name)
            with Image.open(img) as im:
                w, h = im.size
            out.append({"name": name, "resolution": meta["resolution"], "width": w, "height": h,
                        "size_m": [round(w * meta["resolution"], 1), round(h * meta["resolution"], 1)],
                        "mtime": y.stat().st_mtime,
                        "routes": len(list((ROUTES / name).glob("*.json"))) if (ROUTES / name).exists() else 0})
        except Exception as e:  # noqa: BLE001
            out.append({"name": name, "error": str(e)})
    return out


def map_png(name, max_side=400):
    """Anh PNG cua map da luu (mau giong ban do tren web)."""
    _, img = _map_image(name)
    with Image.open(img) as im:
        g = np.asarray(im.convert("L"))
    rgb = np.empty(g.shape + (3,), np.uint8)
    rgb[:] = (17, 21, 28)                 # chua biet
    rgb[g > 250] = (39, 48, 61)           # trong
    rgb[g < 50] = (230, 237, 245)         # vat can
    pal = Image.fromarray(rgb, "RGB")
    pal.thumbnail((max_side, max_side), Image.NEAREST)
    buf = io.BytesIO()
    pal.save(buf, "PNG")
    return buf.getvalue()


def rename_map(old, new):
    check_name(new)
    if map_yaml(new).exists():
        raise ValueError(f"Đã có bản đồ '{new}'")
    meta, img = _map_image(old)
    new_img = MAPS / f"{new}{img.suffix}"
    img.rename(new_img)
    meta["image"] = new_img.name
    map_yaml(new).write_text(yaml.safe_dump(meta, sort_keys=False))
    map_yaml(old).unlink()
    for ext in (".data", ".posegraph"):
        p = MAPS / f"{old}{ext}"
        if p.exists():
            p.rename(MAPS / f"{new}{ext}")
    if (ROUTES / old).exists():
        (ROUTES / old).rename(ROUTES / new)


def delete_map(name):
    _, img = _map_image(name)
    for p in (img, map_yaml(name), MAPS / f"{name}.data", MAPS / f"{name}.posegraph"):
        if p.exists():
            p.unlink()
    shutil.rmtree(ROUTES / name, ignore_errors=True)


# ---------------- Lo trinh ----------------
def list_routes(map_name):
    d = ROUTES / check_name(map_name)
    out = []
    for f in sorted(d.glob("*.json")) if d.exists() else []:
        try:
            r = json.loads(f.read_text())
            out.append({"name": f.stem, "points": len(r.get("waypoints", [])), "loop": r.get("loop", False)})
        except ValueError:
            pass
    return out


def get_route(map_name, name):
    return json.loads((ROUTES / check_name(map_name) / f"{check_name(name)}.json").read_text())


def save_route(map_name, name, data):
    wps = data.get("waypoints", [])
    if not wps:
        raise ValueError("Lộ trình chưa có điểm nào")
    clean = [{"x": float(w["x"]), "y": float(w["y"]), "yaw": float(w.get("yaw", 0.0))} for w in wps]
    d = ROUTES / check_name(map_name)
    d.mkdir(parents=True, exist_ok=True)
    r = {"waypoints": clean, "loop": bool(data.get("loop", False)),
         "pause_s": max(0.0, float(data.get("pause_s", 0.0))), "saved": time.time()}
    (d / f"{check_name(name)}.json").write_text(json.dumps(r, indent=2))
    return r


def delete_route(map_name, name):
    (ROUTES / check_name(map_name) / f"{check_name(name)}.json").unlink(missing_ok=True)


# ---------------- Vi tri cuoi (tu dat initial pose) ----------------
def save_last_pose(map_name, x, y, yaw):
    LAST_POSE_FILE.write_text(json.dumps({"map": map_name, "x": x, "y": y, "yaw": yaw, "t": time.time()}))


def load_last_pose():
    try:
        return json.loads(LAST_POSE_FILE.read_text())
    except (OSError, ValueError):
        return None
