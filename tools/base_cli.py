#!/usr/bin/env python3
"""base_cli.py - Cong cu test de mecanum qua serial (khong can ROS).

Giao thuc: docs/PROTOCOL.md. Thu tu banh: 0 FL, 1 FR, 2 RL, 3 RR.

  python3 tools/base_cli.py --port /dev/ttyUSB0 ping
  python3 tools/base_cli.py --port /dev/ttyUSB0 monitor              # quay tay banh, xem enc
  python3 tools/base_cli.py --port /dev/ttyUSB0 wheel 0 2.0          # FL 2 rad/s trong 3 s
  python3 tools/base_cli.py --port /dev/ttyUSB0 all 2.0              # ca 4 banh
  python3 tools/base_cli.py --port /dev/ttyUSB0 twist 0.2 0 0        # vx vy wz
  python3 tools/base_cli.py --port /dev/ttyUSB0 --time 2 step 8 --csv step.csv
  python3 tools/base_cli.py --port /dev/ttyUSB0 pid 0.02 0.15 0 0.045 0.57
  python3 tools/base_cli.py --port /dev/ttyUSB0 spin 0.5             # ca 4 banh, tien roi lui
  python3 tools/base_cli.py --port /dev/ttyUSB0 reset-enc | imu-setup | disable

KE ROBOT LEN cho banh ho khoi san truoc khi chay wheel/all/step/spin.
Ctrl+C luon gui van toc 0 + tat driver.
"""
import argparse
import csv
import math
import struct
import sys
import time

import serial

WHEEL_R = 0.034        # [m]  giong controllers.yaml
LX_PLUS_LY = 0.271     # [m]
NAMES = ["FL", "FR", "RL", "RR"]

CMD_WHEEL_VEL, CMD_ENABLE, CMD_SET_PID, CMD_RESET_ENC, CMD_IMU_SETUP, CMD_PING = 1, 2, 3, 4, 5, 6
MSG_STATE, MSG_IMU, MSG_INFO = 0x81, 0x82, 0x83
FLAGS = [(1, "EN"), (2, "WD"), (4, "IMU"), (8, "SAT"), (16, "STALL")]
CMD_HZ = 50


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(t, payload=b""):
    body = bytes([t, len(payload)]) + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16(body))


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < 4:
                return out
            t, n = self.buf[2], self.buf[3]
            if n > 96:
                self.errors += 1
                del self.buf[:2]
                continue
            if len(self.buf) < n + 6:
                return out
            body = bytes(self.buf[2:4 + n])
            rx = struct.unpack_from("<H", self.buf, 4 + n)[0]
            if crc16(body) == rx:
                out.append((t, body[2:]))
                del self.buf[:n + 6]
            else:
                self.errors += 1
                del self.buf[:2]


def decode(t, p):
    if t == MSG_STATE and len(p) == 56:
        v = struct.unpack("<I4i4f4fBBH", p)
        return {"t_us": v[0], "enc": v[1:5], "vel": v[5:9], "duty": v[9:13],
                "flags": v[13], "seq": v[14], "age": v[15]}
    if t == MSG_IMU and len(p) == 56:
        v = struct.unpack("<I4f3f3f3f", p)
        return {"t_us": v[0], "q": v[1:5], "gyro": v[5:8], "acc": v[8:11], "rpy": v[11:14]}
    if t == MSG_INFO and len(p) == 16:
        tok, proto, build, cpr = struct.unpack("<IIIf", p)
        return {"token": tok, "proto": proto, "build": build, "cpr": round(cpr, 1)}
    return None


def flag_str(f):
    return " ".join(n for b, n in FLAGS if f & b) or "-"


class Base:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0)
        self.p = Parser()
        self.state = None
        self.imu = None
        self.info = None
        self.n_state = 0
        self.lost = 0
        self._seq = None

    def send(self, t, payload=b""):
        self.ser.write(encode(t, payload))

    def poll(self):
        data = self.ser.read(4096)
        got = []
        for t, p in self.p.feed(data):
            m = decode(t, p)
            if m is None:
                continue
            if t == MSG_STATE:
                if self._seq is not None:
                    self.lost += (m["seq"] - self._seq - 1) & 0xFF
                self._seq = m["seq"]
                self.state = m
                self.n_state += 1
            elif t == MSG_IMU:
                self.imu = m
            elif t == MSG_INFO:
                self.info = m
            got.append((t, m))
        return got

    def wheels(self, w):
        self.send(CMD_WHEEL_VEL, struct.pack("<4f", *w))

    def enable(self, on):
        self.send(CMD_ENABLE, struct.pack("<B", 1 if on else 0))

    def stop(self):
        try:
            for _ in range(3):
                self.wheels([0, 0, 0, 0])
                time.sleep(0.02)
            self.enable(False)
            self.ser.flush()
        except Exception:
            pass

    def ping(self, token=1234, timeout=1.0):
        self.info = None
        self.send(CMD_PING, struct.pack("<I", token))
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.poll()
            if self.info and self.info["token"] == token:
                return self.info
            time.sleep(0.005)
        return None


def twist_to_wheels(vx, vy, wz):
    k = LX_PLUS_LY
    return [(vx - vy - k * wz) / WHEEL_R, (vx + vy + k * wz) / WHEEL_R,
            (vx + vy - k * wz) / WHEEL_R, (vx - vy + k * wz) / WHEEL_R]


def fmt4(v, f="{:7.2f}"):
    return " ".join(f.format(x) for x in v)


def print_state(b):
    s = b.state
    if not s:
        return
    line = (f"enc[{fmt4(s['enc'], '{:8d}')}]  vel[{fmt4(s['vel'])}]  duty[{fmt4(s['duty'], '{:6.2f}')}]"
            f"  {flag_str(s['flags']):<16} age={s['age']:5d}ms")
    if b.imu:
        line += "  rpy[" + fmt4([math.degrees(a) for a in b.imu["rpy"]], "{:6.1f}") + "]"
    print("\r" + line, end="", flush=True)


def run_profile(b, profile, duration, csv_path=None, show=True):
    """profile(t) -> 4 van toc banh. Gui lenh 50 Hz, in trang thai, ghi CSV."""
    rows = []
    t_rate = 1.0 / CMD_HZ
    b.enable(True)
    t0 = time.time()
    next_cmd = t0
    sums = [0.0] * 4
    n = 0
    last_tgt = [0.0] * 4
    while True:
        now = time.time()
        t = now - t0
        if t >= duration:
            break
        if now >= next_cmd:
            last_tgt = profile(t)
            b.wheels(last_tgt)
            next_cmd += t_rate
        for typ, m in b.poll():
            if typ == MSG_STATE:
                rows.append([m["t_us"], round(t, 4)] + list(last_tgt) + list(m["vel"]) + list(m["duty"]) + [m["flags"]])
                if t > duration * 0.5:  # trung binh nua sau = gan xac lap
                    for i in range(4):
                        sums[i] += m["vel"][i]
                    n += 1
        if show:
            print_state(b)
        time.sleep(0.002)
    b.stop()
    if show:
        print()
    if csv_path:
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_us", "t", "tFL", "tFR", "tRL", "tRR", "vFL", "vFR", "vRL", "vRR",
                        "dFL", "dFR", "dRL", "dRR", "flags"])
            w.writerows(rows)
        print(f"Da ghi {len(rows)} dong vao {csv_path}")
    return [x / n for x in sums] if n else None, rows


def report(target, avg, rows, b):
    if avg is None:
        print("KHONG nhan duoc MSG_STATE nao!")
        return
    flags = 0
    for r in rows:
        flags |= r[-1]
    print(f"{'banh':<4} {'dat':>7} {'do (TB nua sau)':>16} {'sai %':>7}")
    for i in range(4):
        err = (avg[i] - target[i]) / target[i] * 100 if abs(target[i]) > 1e-6 else float("nan")
        warn = ""
        if abs(target[i]) > 1e-6:
            if avg[i] * target[i] < 0:
                warn = "  <-- NGUOC CHIEU"
            elif abs(err) > 15:
                warn = "  <-- lech nhieu"
        elif abs(avg[i]) > 0.3:
            warn = "  <-- banh nay khong duoc lenh ma van quay"
        print(f"{NAMES[i]:<4} {target[i]:7.2f} {avg[i]:16.2f} {err:7.1f}{warn}")
    print(f"Co da xuat hien: {flag_str(flags)}   mat goi: {b.lost}   loi CRC: {b.p.errors}")
    if flags & 16:
        print("STALL: duty max ma banh khong quay -> ket co khi, mat nguon motor, hoac motor/encoder nguoc chieu.")
    elif flags & 8:
        print("SAT: co luc duty cham max_duty (binh thuong khi tang toc manh; xau neu keo dai).")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/esp32")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--time", type=float, default=3.0, help="thoi gian chay [s]")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ping")
    sub.add_parser("monitor")
    p = sub.add_parser("wheel"); p.add_argument("index", type=int, choices=range(4)); p.add_argument("w", type=float)
    p = sub.add_parser("all"); p.add_argument("w", type=float)
    p = sub.add_parser("twist"); p.add_argument("vx", type=float); p.add_argument("vy", type=float); p.add_argument("wz", type=float)
    p = sub.add_parser("step"); p.add_argument("w", type=float); p.add_argument("--csv")
    p = sub.add_parser("spin"); p.add_argument("w", type=float, nargs="?", default=1.0)
    p = sub.add_parser("pid")
    for k in ("kp", "ki", "kd", "kff", "max_duty"):
        p.add_argument(k, type=float)
    sub.add_parser("reset-enc")
    sub.add_parser("imu-setup")
    sub.add_parser("disable")
    a = ap.parse_args()

    try:
        b = Base(a.port, a.baud)
    except serial.SerialException as e:
        sys.exit(f"Khong mo duoc {a.port}: {e}\n(quyen cong: sudo usermod -aG dialout $USER roi dang nhap lai)")
    time.sleep(0.1)
    b.ser.reset_input_buffer()

    try:
        if a.cmd == "ping":
            info = b.ping()
            print(info if info else "Khong co tra loi (kiem tra baud, cong, ESP32 boot loop do GPIO12)")
            sys.exit(0 if info else 1)
        if a.cmd == "monitor":
            print("Ctrl+C de thoat. Driver TAT -> quay tay banh duoc.")
            while True:
                b.poll(); print_state(b); time.sleep(0.02)
        if a.cmd == "pid":
            b.send(CMD_SET_PID, struct.pack("<5f", a.kp, a.ki, a.kd, a.kff, a.max_duty))
            print("Da gui PID (chi luu RAM, mat khi reset ESP32)")
            return
        if a.cmd == "reset-enc":
            b.send(CMD_RESET_ENC); print("Da reset encoder"); return
        if a.cmd == "imu-setup":
            b.send(CMD_IMU_SETUP); time.sleep(1.5); print("Da gui lenh cau hinh IMU"); return
        if a.cmd == "disable":
            b.stop(); print("Da tat driver"); return

        if b.ping() is None:
            sys.exit("ESP32 khong tra loi PING -> dung.")
        print(f"ESP32: {b.info}")

        if a.cmd == "wheel":
            tgt = [0.0] * 4; tgt[a.index] = a.w
            print(f"Banh {NAMES[a.index]} = {a.w} rad/s trong {a.time} s. Kiem tra: banh quay TIEN?")
            avg, rows = run_profile(b, lambda t: tgt, a.time)
            report(tgt, avg, rows, b)
        elif a.cmd == "all":
            tgt = [a.w] * 4
            avg, rows = run_profile(b, lambda t: tgt, a.time)
            report(tgt, avg, rows, b)
        elif a.cmd == "twist":
            tgt = twist_to_wheels(a.vx, a.vy, a.wz)
            print(f"twist vx={a.vx} vy={a.vy} wz={a.wz} -> banh {fmt4(tgt)} rad/s")
            avg, rows = run_profile(b, lambda t: tgt, a.time)
            report(tgt, avg, rows, b)
        elif a.cmd == "step":
            # 0.3 s dung yen, sau do nhay bac len w
            tgt = [a.w] * 4
            avg, rows = run_profile(b, lambda t: tgt if t > 0.3 else [0.0] * 4, a.time + 0.3, a.csv)
            report(tgt, avg, rows, b)
        elif a.cmd == "spin":
            half = a.time / 2
            print(f"Ca 4 banh: +{a.w} rad/s {half:.1f} s, roi -{a.w} rad/s {half:.1f} s")
            run_profile(b, lambda t: [a.w] * 4 if t < half else [-a.w] * 4, a.time)
            print(f"mat goi: {b.lost}  loi CRC: {b.p.errors}")
    except KeyboardInterrupt:
        print("\nDung.")
    finally:
        b.stop()
        b.ser.close()


if __name__ == "__main__":
    main()
