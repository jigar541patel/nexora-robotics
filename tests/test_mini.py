import socket
import threading
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from core.mini import Pilot, Sonar, STOP
from hardware.mini_link import MiniLink
from hardware.camera import Camera
from simulation.mini import MiniSim


class Bench:
    def __init__(self):
        self.sonar = Sonar(1.,1.,1.)
        self.last = STOP
        self.closed = False

    def exchange(self, wheels):
        self.last = wheels
        return self.sonar

    def close(self):
        self.last = STOP
        self.closed = True


class MiniTests(unittest.TestCase):
    def test_switch_requires_fresh_reading_and_rearm(self):
        a, b = Bench(), Bench()
        pilot = Pilot(a)
        pilot.tick()
        pilot.armed = pilot.auto = True
        pilot.tick()
        self.assertGreater(a.last[0],0)
        pilot.switch(b)
        self.assertTrue(a.closed)
        self.assertEqual(a.last, STOP)
        self.assertFalse(pilot.ranges.valid())
        self.assertFalse(pilot.auto)
        pilot.tick(1,0)
        self.assertEqual(b.last, STOP)
        pilot.switch(a)
        self.assertTrue(b.closed)

    def test_guard_and_manual_takeover(self):
        drive = Bench()
        pilot = Pilot(drive)
        drive.sonar = Sonar(.8,.19,.3)
        pilot.tick()
        pilot.armed = True
        pilot.tick(1,0)
        self.assertEqual(drive.last,STOP)
        pilot.auto = True
        pilot.tick()
        self.assertLess(drive.last[0],0)
        pilot.tick(-1,0)
        self.assertFalse(pilot.auto)
        drive.sonar = Sonar(0, .5, 1)
        pilot.tick()
        self.assertFalse(pilot.armed)
        self.assertFalse(Sonar(float('nan'),1,1).valid())

    def test_physics_avoidance(self):
        sim = MiniSim()
        pilot = Pilot(sim)
        pilot.tick()
        pilot.armed = pilot.auto = True
        for _ in range(300):
            pilot.tick()
            for c in sim.data.contact:
                self.assertIn(sim.model.geom('ground').id, c.geom)
        self.assertGreater(abs(sim.base.xpos[1]),1)
        self.assertGreater(sim.base.xpos[0],-2.6)

    def test_lost_or_stale_reply_disarms(self):
        with patch('hardware.mini_link.socket.socket') as factory:
            sock = factory.return_value
            drive = MiniLink()
            pilot = Pilot(drive)
            for fault in (socket.timeout(), b'N1 0 1 600 700 800', b'bad'):
                with patch('hardware.mini_link.secrets.randbits', return_value=33):
                    sock.recv.side_effect = [b'N1 33 99 300 700 800', fault]
                    pilot.tick()
                    pilot.armed = True
                    pilot.tick(1)
                    self.assertFalse(pilot.armed)
                    self.assertEqual(drive.ticket,0)
                    sock.send.assert_called_with(b'STOP')

    def test_camera_jpeg(self):
        with patch('hardware.camera.urllib.request.urlopen') as url:
            body = url.return_value.__enter__.return_value
            body.read.return_value = cv2.imencode('.jpg',np.zeros((48,64,3),np.uint8))[1].tobytes()
            with patch('hardware.camera.threading.Thread'):
                cam = Camera('http://example.invalid/capture')
            with patch.object(cam.done,'is_set',side_effect=[False,True]):
                cam.read()
            self.assertEqual(cam.frame().shape,(48,64,3))
            cam.close()

    def test_udp_exchange(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server:
            server.bind(('127.0.0.1',0))
            server.settimeout(1)
            messages = []
            def respond():
                for i in (44,45):
                    packet, addr = server.recvfrom(128)
                    messages.append(packet.split())
                    server.sendto(b'N1 '+messages[-1][1]+f' {i} 450 600 800'.encode(),addr)
                messages.append(server.recvfrom(128)[0].split())
            worker = threading.Thread(target=respond)
            worker.start()
            link = MiniLink(*server.getsockname())
            try:
                self.assertEqual(link.exchange((.6,.6)),Sonar(.45,.60,.80))
                link.exchange((.8,-.4))
            finally:
                link.close()
                worker.join()
            self.assertEqual(messages[0][2:],[b'0',b'0',b'0'])
            self.assertEqual(messages[1][2:],[b'44',b'80',b'-40'])
            self.assertEqual(messages[2],[b'STOP'])
