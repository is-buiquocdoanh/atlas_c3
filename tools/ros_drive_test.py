#!/usr/bin/env python3
"""ros_drive_test.py - Test dieu khien tu ROS: gui /cmd_vel, doc /joint_states + odometry.

Chay sau khi da launch bringup:
  ros2 launch c3_bringup bringup.launch.py port:=/dev/ttyUSB0
  python3 tools/ros_drive_test.py            # chay het cac bai test
  python3 tools/ros_drive_test.py --speed 0.1 --time 2

KE ROBOT LEN (banh ho khoi san) neu khong muon robot chay that.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

R = 0.0331
K = 0.2765
JOINTS = ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"]
NAMES = ["FL", "FR", "RL", "RR"]


def ik(vx, vy, wz):
    return [(vx - vy - K * wz) / R, (vx + vy + K * wz) / R, (vx + vy - K * wz) / R, (vx - vy + K * wz) / R]


class Tester(Node):
    def __init__(self):
        super().__init__("drive_test")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.js = None
        self.odom = None
        self.filt = None
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(Odometry, "/mecanum_drive_controller/odometry", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Odometry, "/odometry/filtered", lambda m: setattr(self, "filt", m), 10)

    def on_js(self, m):
        d = dict(zip(m.name, m.velocity))
        if all(j in d for j in JOINTS):
            self.js = [d[j] for j in JOINTS]

    def spin_for(self, dt):
        t_end = time.time() + dt
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive(self, vx, vy, wz, duration):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        sums, n = [0.0] * 4, 0
        o0 = self.odom
        t0 = time.time()
        next_pub = t0
        while time.time() - t0 < duration:
            if time.time() >= next_pub:
                self.pub.publish(msg)
                next_pub += 0.05  # 20 Hz
            rclpy.spin_once(self, timeout_sec=0.01)
            if time.time() - t0 > duration * 0.5 and self.js:
                sums = [s + v for s, v in zip(sums, self.js)]
                n += 1
        self.pub.publish(Twist())
        self.spin_for(0.8)  # cho dung han
        avg = [s / n for s in sums] if n else None
        return avg, o0, self.odom


def pose(o):
    p = o.pose.pose
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return p.position.x, p.position.y, yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=0.2, help="m/s cho tien/ngang")
    ap.add_argument("--wz", type=float, default=0.8, help="rad/s cho xoay")
    ap.add_argument("--time", type=float, default=3.0)
    a = ap.parse_args()

    rclpy.init()
    t = Tester()
    t.get_logger().info("Doi /joint_states va odometry...")
    t_end = time.time() + 10
    while (t.js is None or t.odom is None) and time.time() < t_end:
        rclpy.spin_once(t, timeout_sec=0.1)
    if t.js is None or t.odom is None:
        print("Khong nhan duoc /joint_states hoac odometry. Bringup da chay chua?")
        return 1

    tests = [("Tien", a.speed, 0, 0), ("Lui", -a.speed, 0, 0), ("Ngang trai", 0, a.speed, 0),
             ("Ngang phai", 0, -a.speed, 0), ("Xoay trai (CCW)", 0, 0, a.wz), ("Cheo", a.speed, a.speed, 0)]
    ok_all = True
    try:
        for name, vx, vy, wz in tests:
            tgt = ik(vx, vy, wz)
            avg, o0, o1 = t.drive(vx, vy, wz, a.time)
            x0, y0, th0 = pose(o0)
            x1, y1, th1 = pose(o1)
            # doi do dich chuyen sang khung robot luc bat dau
            dx, dy = x1 - x0, y1 - y0
            fx = math.cos(th0) * dx + math.sin(th0) * dy
            fy = -math.sin(th0) * dx + math.cos(th0) * dy
            dth = math.degrees(math.atan2(math.sin(th1 - th0), math.cos(th1 - th0)))
            print(f"\n== {name}: vx={vx} vy={vy} wz={wz}")
            ok = True
            for i in range(4):
                err = abs(avg[i] - tgt[i]) / max(abs(tgt[i]), 1e-6) * 100
                bad = avg[i] * tgt[i] < 0 or err > 15
                ok &= not bad
                print(f"  {NAMES[i]}: dat {tgt[i]:6.2f}  do {avg[i]:6.2f} rad/s  {'<-- SAI' if bad else 'OK'}")
            print(f"  odom: tien {fx:+.3f} m  ngang {fy:+.3f} m  xoay {dth:+.1f} deg")
            ok_all &= ok
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            t.pub.publish(Twist())
            time.sleep(0.02)
        t.destroy_node()
        rclpy.shutdown()
    print("\nKET QUA:", "TAT CA DAT" if ok_all else "CO BAI KHONG DAT")
    return 0 if ok_all else 1


if __name__ == "__main__":
    raise SystemExit(main())
