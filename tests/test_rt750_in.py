"""Offline checks for the existing inbound 750 feedback stream."""
import io
import math
import struct
import unittest

from cooking.assets import PROJECT
from tools.real.rt750_in import Peer, sdk_layout, stream_rt


class RtInputTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.layout=sdk_layout(PROJECT/"vendor/essential/teleop/tianji_v0408/readwait")

    def sample(self, *, ip=190, port=3721, fault=0, left=30, seq=45):
        rt=self.layout()
        rt.m_RT_FrameSerial=seq
        rt.m_ARMS[0].m_ARM_State.m_ERRCode=fault
        for arm,value in zip(rt.m_ARMS,(left,-60)):
            arm.m_ARM_IN.m_ARM_CMD_Joint_Pos[:]=[99]*7
            arm.m_ARM_OUT.m_ARM_FBK_Joint_Pos[:]=[value]*7
        header=struct.pack("<IHHIIII",0xa1b2c3d4,2,4,0,0,1450,1)
        hdr=bytearray(44)
        hdr[12:15]=bytes((8,0,69))
        hdr[23]=17
        hdr[26:34]=bytes((6,6,7,ip,6,6,7,168))
        hdr[36:40]=struct.pack("!HH",port,1366)
        pkt=struct.pack("<IIII",13,50,1400,1400)+hdr+bytes(rt)
        return list(stream_rt(io.BytesIO(header+pkt), self.layout))

    def test_matching(self):
        seq,ts,a,b=self.sample()[0]
        self.assertEqual(ts,13_000_050_000)
        self.assertEqual(a,(math.radians(30),)*7)
        self.assertEqual(b,(math.radians(-60),)*7)
        for reverse in (False, True):
            peer=Peer()
            messages=[("rt",seq,ts,b,a),("ros",seq,ts+2_000_000,b)]
            if reverse:
                messages.reverse()
            self.assertIsNone(peer.add(*messages[0]))
            self.assertEqual(peer.add(*messages[1]),("A",ts,seq,a))

    def test_reject(self):
        for change in [dict(ip=191),dict(port=3722),dict(fault=2),dict(left=0),
                       dict(left=math.nan),dict(seq=0)]:
            self.assertFalse(self.sample(**change))
        seq,ts,a,b=self.sample()[0]
        for key,t,q in [(seq+1,ts,b),(seq,ts+51_000_000,b),(seq,ts,a)]:
            peer=Peer()
            peer.add("rt",seq,ts,b,a)
            self.assertIsNone(peer.add("ros",key,t,q))
