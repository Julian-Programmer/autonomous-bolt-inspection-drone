"""
vision_link.py - small local link (UDP on this Mac) between mission_mav.py and uwb/virtual_uwb.py.

  mission -> UWB script : drone velocity (20 Hz). A camera fix is ~0.3 s old when it is ready; the UWB script
                          adds the distance flown since the photo, so PX4 gets a position for NOW.
  UWB script -> mission : age of the last camera fix and distance to the board, for the close-up safety stop.
"""
import json
import socket
import time
from collections import deque

PORT_VEL, PORT_STATUS = 14601, 14602


class Link:
    def __init__(self, rx_port, tx_port):
        self.tx = ("127.0.0.1", tx_port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setblocking(False)
        try:
            self.s.bind(("127.0.0.1", rx_port))
        except OSError:
            print(f"!! port {rx_port} is busy (another mission / virtual_uwb.py running?)")

    def send(self, **kw):
        try:
            self.s.sendto(json.dumps(kw).encode(), self.tx)
        except OSError:
            pass

    def recv(self):
        out = []
        while True:
            try:
                out.append(json.loads(self.s.recv(2048)))
            except (BlockingIOError, ConnectionError):
                return out
            except (OSError, ValueError):
                return out


class Motion:
    """Recent drone velocity -> displacement between two times."""

    def __init__(self):
        self.v = deque(maxlen=200)                     # (t, vn, ve)

    def add(self, t, vn, ve):
        self.v.append((t, vn, ve))

    def moved(self, t_from, t_to):
        """(dn, de) flown from t_from to t_to, or None if the velocity data does not cover it."""
        v = self.v
        if len(v) < 2 or v[0][0] > t_from or v[-1][0] < t_to - 0.3:
            return None
        dn = de = 0.0
        pts = [p for p in v if p[0] < t_to]
        for i, (t, vn, ve) in enumerate(pts):          # each velocity holds until the next sample
            a, b = max(t, t_from), (pts[i + 1][0] if i + 1 < len(pts) else t_to)
            if b > a:
                dn, de = dn + vn * (b - a), de + ve * (b - a)
        return dn, de


def camera_now(fix, motion, now):
    """Camera fix (t_photo, n, e, ...) -> (n, e, sigma, age) valid for `now`, or None when too old."""
    age = now - fix[0]
    d = motion.moved(fix[0], now)
    if d is not None and age < 1.2:
        return fix[1] + d[0], fix[2] + d[1], 0.06 + 0.10 * age, age
    if d is None and age < 0.6:                        # no velocity (e.g. teleop): old position, trust it less
        return fix[1], fix[2], 0.06 + 0.5 * age, age
    return None
