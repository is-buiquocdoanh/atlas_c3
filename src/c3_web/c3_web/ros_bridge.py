"""Node ROS cua web: teleop (co deadman), TF, scan, map, Nav2 (goal + route), dat tham so luc chay."""
import math
import threading
import time

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
import tf2_ros

WHEELS = ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"]
TELEOP_TIMEOUT = 0.35   # s: khong nhan lenh tu web -> dung (deadman)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class RateMeter:
    def __init__(self):
        self.n, self.t0, self.rate, self.last = 0, time.time(), 0.0, 0.0

    def tick(self):
        self.n += 1
        self.last = time.time()

    def update(self):
        now = time.time()
        dt = now - self.t0
        if dt >= 1.0:
            self.rate, self.n, self.t0 = self.n / dt, 0, now
        elif now - self.t0 > 3.0:
            self.rate = 0.0
        return self.rate


class RosBridge(Node):
    def __init__(self, get_settings):
        super().__init__("atlas_web")
        self.get_settings = get_settings
        self.lock = threading.Lock()

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, "/plan", self._on_plan, 1)
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.create_subscription(Imu, "/imu_sensor_broadcaster/imu", self._on_imu, qos_profile_sensor_data)

        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.wp_client = ActionClient(self, FollowWaypoints, "follow_waypoints")

        self.map_msg, self.map_version = None, 0
        self.scan_msg = None
        self.plan, self.plan_version = [], 0
        self.odom_twist = (0.0, 0.0, 0.0)
        self.wheels = [0.0] * 4
        self.imu = {"wz": 0.0, "ax": 0.0, "ay": 0.0, "az": 0.0}
        self.rates = {k: RateMeter() for k in ("scan", "joint_states", "imu", "odom", "map")}

        self.teleop = (0.0, 0.0, 0.0)
        self.teleop_t = 0.0
        self.teleop_active = False
        self.estop_until = 0.0

        self.goal_handle = None
        self.nav = {"status": "idle", "kind": None, "detail": "", "target": None, "route": None,
                    "waypoint": None, "total": None, "distance": None, "loop_count": 0}
        self.route_req = None   # (poses_xyz, loop) dang chay

        self.create_timer(0.05, self._teleop_tick)

    # ---------------- callbacks ----------------
    def _on_map(self, m):
        with self.lock:
            self.map_msg = m
            self.map_version += 1
        self.rates["map"].tick()

    def _on_scan(self, m):
        self.scan_msg = m
        self.rates["scan"].tick()

    def _on_plan(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        step = max(1, len(pts) // 300)
        with self.lock:
            self.plan = [round(c, 3) for xy in pts[::step] + pts[-1:] for c in xy] if pts else []
            self.plan_version += 1

    def _on_odom(self, m):
        t = m.twist.twist
        self.odom_twist = (t.linear.x, t.linear.y, t.angular.z)
        self.rates["odom"].tick()

    def _on_js(self, m):
        d = dict(zip(m.name, m.velocity))
        if all(j in d for j in WHEELS):
            self.wheels = [d[j] for j in WHEELS]
        self.rates["joint_states"].tick()

    def _on_imu(self, m):
        a = m.linear_acceleration
        self.imu = {"wz": m.angular_velocity.z, "ax": a.x, "ay": a.y, "az": a.z}
        self.rates["imu"].tick()

    # ---------------- TF / pose ----------------
    def global_frame(self):
        return "map" if self.localized() else "odom"

    def localized(self, max_age=1.5):
        """TF map->odom phai MOI (AMCL / slam_toolbox phat lai lien tuc). TF cu con trong bo dem
        (vd. cua slam_toolbox sau khi doi che do) khong duoc tinh la da dinh vi."""
        try:
            t = self.tf.lookup_transform("map", "odom", Time())
        except tf2_ros.TransformException:
            return False
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        return now - stamp < max_age     # AMCL hay dat stamp o tuong lai (transform_tolerance) -> am cung OK

    def clear_tf(self):
        self.tf.clear()

    def lookup(self, target, source):
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except tf2_ros.TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def robot_pose(self):
        frame = self.global_frame()
        p = self.lookup(frame, "base_footprint")
        return (frame, p) if p else (None, None)

    def scan_points(self, max_pts=360):
        m = self.scan_msg
        if m is None:
            return None, []
        frame = self.global_frame()
        tf = self.lookup(frame, m.header.frame_id)
        if tf is None:
            return None, []
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(len(r), dtype=np.float32) * m.angle_increment
        ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < m.range_max)
        r, a = r[ok], a[ok]
        if len(r) > max_pts:
            idx = np.linspace(0, len(r) - 1, max_pts).astype(int)
            r, a = r[idx], a[idx]
        x, y, th = tf
        xs = x + r * np.cos(a + th)
        ys = y + r * np.sin(a + th)
        return frame, np.round(np.column_stack([xs, ys]).ravel(), 3).tolist()

    # ---------------- teleop ----------------
    def set_teleop(self, vx, vy, wz):
        s = self.get_settings()["teleop"]
        lin, ang = s["max_linear"], s["max_angular"]
        vx = max(-lin, min(lin, float(vx)))
        vy = max(-lin, min(lin, float(vy)))
        wz = max(-ang, min(ang, float(wz)))
        moving = abs(vx) + abs(vy) + abs(wz) > 1e-3
        if moving and self.nav["status"] == "active":
            self.cancel_all("Lái tay → hủy dẫn đường")
        self.teleop = (vx, vy, wz)
        self.teleop_t = time.time()

    def _teleop_tick(self):
        now = time.time()
        if now < self.estop_until:
            self.cmd_pub.publish(Twist())
            return
        if now - self.teleop_t < TELEOP_TIMEOUT:
            vx, vy, wz = self.teleop
            if abs(vx) + abs(vy) + abs(wz) > 1e-3 or self.teleop_active:
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
                self.cmd_pub.publish(msg)
                self.teleop_active = abs(vx) + abs(vy) + abs(wz) > 1e-3
        elif self.teleop_active:
            self.cmd_pub.publish(Twist())
            self.teleop_active = False

    def estop(self):
        self.cancel_all("DỪNG KHẨN CẤP")
        self.teleop = (0.0, 0.0, 0.0)
        self.estop_until = time.time() + 1.0

    # ---------------- Nav2 ----------------
    def set_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(float(yaw))
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25 ** 2
        cov[35] = math.radians(10) ** 2
        m.pose.covariance = cov
        self.init_pub.publish(m)

    def _pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        o = p.pose.orientation
        o.x, o.y, o.z, o.w = quat(float(yaw))
        return p

    def _set_nav(self, **kw):
        with self.lock:
            self.nav.update(kw)

    def send_goal(self, x, y, yaw):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            raise RuntimeError("Nav2 chưa sẵn sàng (chưa ở chế độ dẫn đường?)")
        self.cancel_all(None)
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(x, y, yaw)
        self._set_nav(status="active", kind="goal", detail="Đang đi tới đích", target=[x, y, yaw],
                      route=None, waypoint=None, total=None, distance=None)
        fut = self.nav_client.send_goal_async(goal, feedback_callback=self._goal_fb)
        fut.add_done_callback(self._accepted)

    def _goal_fb(self, fb):
        self._set_nav(distance=round(fb.feedback.distance_remaining, 2))

    def run_route(self, name, waypoints, loop):
        if not self.wp_client.wait_for_server(timeout_sec=1.0):
            raise RuntimeError("Nav2 chưa sẵn sàng (chưa ở chế độ dẫn đường?)")
        self.cancel_all(None)
        self.route_req = (name, [(w["x"], w["y"], w["yaw"]) for w in waypoints], bool(loop))
        self._set_nav(loop_count=0)
        self._send_route()

    def _send_route(self):
        name, pts, loop = self.route_req
        goal = FollowWaypoints.Goal()
        goal.poses = [self._pose(*p) for p in pts]
        self._set_nav(status="active", kind="route", route=name, waypoint=0, total=len(pts),
                      detail=f"Lộ trình {name}" + (" (lặp)" if loop else ""), target=None, distance=None)
        fut = self.wp_client.send_goal_async(goal, feedback_callback=self._route_fb)
        fut.add_done_callback(self._accepted)

    def _route_fb(self, fb):
        self._set_nav(waypoint=int(fb.feedback.current_waypoint))

    def _accepted(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self._set_nav(status="aborted", detail="Nav2 từ chối mục tiêu")
            self.route_req = None
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f, g=gh: self._done(f, g))

    def _done(self, fut, gh):
        if gh is not self.goal_handle:
            return   # ket qua cua muc tieu cu da bi thay the
        self.goal_handle = None
        res = fut.result()
        st = res.status
        if st == GoalStatus.STATUS_SUCCEEDED:
            if self.nav["kind"] == "route":
                missed = list(res.result.missed_waypoints)
                if self.route_req and self.route_req[2]:
                    with self.lock:
                        self.nav["loop_count"] += 1
                    self._send_route()
                    return
                self.route_req = None
                self._set_nav(status="succeeded", waypoint=self.nav["total"],
                              detail="Xong lộ trình" + (f", bỏ qua điểm {[i + 1 for i in missed]}" if missed else ""))
            else:
                self._set_nav(status="succeeded", detail="Đã tới đích", distance=0.0)
        elif st == GoalStatus.STATUS_CANCELED:
            self.route_req = None
            if self.nav["status"] == "active":
                self._set_nav(status="canceled", detail="Đã hủy")
        else:
            self.route_req = None
            self._set_nav(status="aborted", detail="Nav2 báo thất bại (không tìm được đường / bị kẹt)")

    def cancel_all(self, reason="Đã hủy"):
        self.route_req = None
        gh, self.goal_handle = self.goal_handle, None
        if gh is not None:
            gh.cancel_goal_async()
        if reason and self.nav["status"] == "active":
            self._set_nav(status="canceled", detail=reason)
        elif reason is None and self.nav["status"] == "active":
            self._set_nav(status="idle")

    def reset_nav_state(self):
        self.route_req = None
        self.goal_handle = None
        self._set_nav(status="idle", kind=None, detail="", target=None, route=None, waypoint=None,
                      total=None, distance=None)
        with self.lock:
            self.plan, self.plan_version = [], self.plan_version + 1

    # ---------------- tham so luc chay ----------------
    def set_params(self, node, values, timeout=2.0):
        """values: {ten: float | int | [float]} -> SetParameters. Tra ve danh sach loi."""
        cli = self.create_client(SetParameters, f"/{node}/set_parameters")
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return [f"{node}: không kết nối được"]
            req = SetParameters.Request()
            for k, v in values.items():
                pv = ParameterValue()
                if isinstance(v, (list, tuple)):
                    pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in v]
                elif isinstance(v, int):
                    pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, v
                else:
                    pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(v)
                req.parameters.append(Parameter(name=k, value=pv))
            fut = cli.call_async(req)
            t_end = time.time() + timeout
            while not fut.done() and time.time() < t_end:
                time.sleep(0.02)
            if not fut.done():
                return [f"{node}: hết thời gian"]
            return [f"{node}.{p.name}: {r.reason}" for p, r in zip(req.parameters, fut.result().results)
                    if not r.successful]
        finally:
            self.destroy_client(cli)

    def status(self):
        return {"rates": {k: round(v.update(), 1) for k, v in self.rates.items()},
                "wheels": [round(w, 2) for w in self.wheels],
                "odom_twist": [round(v, 3) for v in self.odom_twist],
                "imu": {k: round(v, 3) for k, v in self.imu.items()}}
