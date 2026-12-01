import math
from pathlib import Path
import socket
import struct
import tempfile
import threading
import time
import unittest

import motus_wave as motus


def feedback_packet(status=3,pose=(0.,)*6):
    return struct.pack('<4B24f2I',55,status,0,0,*motus.wire_pose(pose),*((0.,)*18),101,1234)


class MotusTests(unittest.TestCase):
    def test_command_layout_and_units(self):
        packet=motus.encode_command(9,(1,2,3,10,-20,30),1234)
        self.assertEqual(len(packet),180)
        self.assertEqual(packet[:8],bytes([55,9,0,0,0,0,0,0]))
        values=struct.unpack_from('<6f',packet,8)
        for value,expected in zip(values,(1,2,3,.01,-.02,.03)):
            self.assertAlmostEqual(value,expected,places=6)
        self.assertEqual(packet[32:176],bytes(144))
        self.assertEqual(struct.unpack_from('<I',packet,176)[0],1234)
        self.assertEqual(motus.encode_command(2,(1,)*6)[8:176],bytes(168))

    def test_feedback_and_invalid_frames(self):
        value=motus.decode_feedback(feedback_packet(4,(1,2,3,10,20,30)))
        self.assertEqual(value.status,4)
        self.assertAlmostEqual(value.pose[5],30,places=4)
        self.assertEqual(value.timestamp,1234)
        invalid=bytearray(feedback_packet())
        struct.pack_into('<f',invalid,4,math.nan)
        for packet in (b'bad',bytes(108),bytes(invalid)):
            with self.assertRaises(ValueError):
                motus.decode_feedback(packet)

    def test_export_and_boundaries(self):
        for mode in ('multisine','irregular'):
            rows=motus.make_trajectory(motus.Wave([2,2,1,10,10,20],mode=mode))
            self.assertEqual(len(rows),3601)
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'wave.txt'
                motus.save_script(path,rows)
                loaded=motus.load_script(path)
                self.assertEqual(len(loaded),3601)
                self.assertEqual(len(path.read_text().splitlines()[0].split(',')),7)
                motus.validate(loaded)
        with self.assertRaises(ValueError):
            motus.Wave([0,0,0,0,0,200])
        with self.assertRaises(ValueError):
            motus.make_trajectory(motus.Wave([12,12,0,0,0,0],period=.5))

    def test_connection_endpoint_velocity(self):
        wave=motus.Wave([1,1,1,5,5,5])
        rows=motus.connect(((0.,)*6,)*3,wave.state(0),3.)
        delta=[(3*wave.state(0)[0][i]-4*rows[-1][i]+rows[-2][i])/(2*motus.DT) for i in range(6)]
        for observed,expected in zip(delta,wave.state(0)[1]):
            self.assertAlmostEqual(observed,expected,delta=.003)

    def test_udp_follow_on_loopback(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as local_probe:
            local_probe.bind(('127.0.0.1',0))
            local=local_probe.getsockname()
        server=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        if hasattr(socket,'SIO_UDP_CONNRESET'):
            server.ioctl(socket.SIO_UDP_CONNRESET,False)
        server.bind(('127.0.0.1',0))
        remote=server.getsockname()
        server.settimeout(.005)
        stop=threading.Event()
        commands=[]
        def emulate():
            state=3
            while not stop.is_set():
                server.sendto(feedback_packet(state),local)
                try:
                    packet,_=server.recvfrom(4096)
                except (socket.timeout,ConnectionResetError):
                    continue
                commands.append(packet)
                state=4 if packet[1]==9 else 3
        thread=threading.Thread(target=emulate,daemon=True)
        thread.start()
        try:
            motus.stream([(0.,)*6]*31,local,remote,'little',55,'ms')
            deadline=time.monotonic()+.2
            while (not commands or commands[-1][1]!=2) and time.monotonic()<deadline:
                time.sleep(.005)
        finally:
            stop.set()
            thread.join(timeout=1)
            server.close()
        self.assertEqual([p[1] for p in commands],[9]*31+[2])
        self.assertTrue(all(len(packet)==180 for packet in commands))


if __name__=='__main__':
    unittest.main()
