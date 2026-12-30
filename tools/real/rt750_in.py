"""Read only existing inbound M6Lite750 RT copies on stdin. No device calls or sockets."""
import ctypes
import importlib.util
import math
import struct
import sys
from threading import Lock

from cooking.sim2real.feedback import angles


def sdk_layout(sdk):
    # The caller checks the vendored 00040800 manifest before importing.
    path = sdk/"PYTHON_SDK/GentoRobot.py"
    spec = importlib.util.spec_from_file_location("gento750_layout", path)
    g = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(g)
    if ctypes.sizeof(g.ROBOT_RT) != 1356 or sys.byteorder != "little":
        raise ValueError("Unexpected SDK RT layout")
    return g.ROBOT_RT


def stream_rt(src, layout):
    """Classic little-endian libpcap, Ethernet, fixed local workcell, UDP RT only."""
    head = src.read(24)
    if len(head) != 24 or head[:4] not in (b'\xd4\xc3\xb2\xa1', b'\x4d\x3c\xb2\xa1') or int.from_bytes(head[20:24], "little") != 1:
        raise ValueError("No Ethernet RT input")
    scale = 1000 if head[0] == 212 else 1
    while header := src.read(16):
        sec, frac, n, full = struct.unpack("<IIII", header)
        if not 42 <= n <= 1518:
            raise ValueError("Unexpected frame size")
        buf = src.read(n)
        if len(buf) != n or full != n or buf[12:14] != b'\x08\x00' or buf[23] != 17:
            continue
        if buf[26:34] != bytes((6,6,7,190,6,6,7,168)) or buf[14] != 0x45:
            continue
        if struct.unpack_from("!HH", buf, 36) != (3721, 1366) or n != 1400:
            continue
        # SDK RobotCtrl.cpp copies the bytes after the two-byte RT prefix.
        rt = layout.from_buffer_copy(buf, 44)
        seq = int(rt.m_RT_FrameSerial)
        if seq <= 0 or any(a.m_ARM_State.m_ERRCode for a in rt.m_ARMS):
            continue
        try:
            a,b = [angles(side, map(math.radians, arm.m_ARM_OUT.m_ARM_FBK_Joint_Pos))
                   for side, arm in zip(("A","B"), rt.m_ARMS)]
        except ValueError:
            continue
        if any(a) and any(b):
            yield seq, sec*10**9+frac*scale, a, b


class Peer:
    """Only return A on the same SDK serial and with all seven B values verified."""
    def __init__(self):
        self.rt, self.ros = {}, {}
        self.lock = Lock()
        self.latest = None
        self.matched = 0

    def add(self, source, seq, stamp, q, a=None):
        with self.lock:
            if source == "rt":
                self.rt[seq] = stamp, q, a
            else:
                self.ros[seq] = stamp, q
            for cache in (self.rt, self.ros):
                if len(cache) > 2048:
                    for old in list(cache)[:512]:
                        del cache[old]
            if seq not in self.rt or seq not in self.ros:
                return
            ts, b, left = self.rt.pop(seq)
            ros_stamp, right = self.ros.pop(seq)
            if abs(ts-ros_stamp) > 50_000_000 or max(abs(x-y) for x,y in zip(b,right)) > 1.e-7:
                return
            if self.latest is not None and ts <= self.latest:
                return
            self.latest = ts
            self.matched += 1
            return "A", ts, seq, left
