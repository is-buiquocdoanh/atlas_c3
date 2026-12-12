"""Quan ly cac tien trinh `ros2 launch` do web bat/tat (moi tien trinh 1 process group)."""
import collections
import os
import re
import signal
import subprocess
import threading
import time

ANSI = re.compile(r"\x1b\[[0-9;]*m")


class Proc:
    def __init__(self, name):
        self.name = name
        self.popen = None
        self.cmd = None
        self.started = None
        self.log = collections.deque(maxlen=400)
        self.lock = threading.Lock()

    @property
    def alive(self):
        return self.popen is not None and self.popen.poll() is None

    def info(self):
        rc = None if self.popen is None else self.popen.poll()
        return {"name": self.name, "alive": self.alive, "returncode": rc,
                "cmd": " ".join(self.cmd) if self.cmd else None,
                "uptime": round(time.time() - self.started) if self.alive else None}

    def start(self, cmd):
        with self.lock:
            if self.alive:
                return
            self.cmd = cmd
            self.log.append(f"$ {' '.join(cmd)}")
            env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
            self.popen = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                          stdin=subprocess.DEVNULL, start_new_session=True, env=env,
                                          text=True, errors="replace", bufsize=1)
            self.started = time.time()
            threading.Thread(target=self._reader, args=(self.popen,), daemon=True).start()

    def _reader(self, p):
        for line in p.stdout:
            self.log.append(ANSI.sub("", line.rstrip()))
        self.log.append(f"[web] tien trinh ket thuc, ma {p.wait()}")

    def stop(self, timeout=15.0):
        """SIGINT (nhu Ctrl+C) -> doi -> SIGTERM -> SIGKILL, cho ca process group."""
        with self.lock:
            p = self.popen
            if p is None or p.poll() is not None:
                return
            for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 3.0)):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    return
                try:
                    p.wait(wait)
                    return
                except subprocess.TimeoutExpired:
                    self.log.append(f"[web] chua dung sau {wait}s, gui tin hieu manh hon")
