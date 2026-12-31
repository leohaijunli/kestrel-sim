import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from fw_metrics import orbit_crossings
from fw_sitl import Link, M, mission


class LaunchTests(unittest.TestCase):
    def setUp(self):
        link = self.link = Link.__new__(Link)
        link.armed = link.qgc = True
        link.seq = link.checked = link.k = link.mode = link.submode = 0
        link.request_tick = -250
        link.gs = Mock()
        link.home = dict(lat_deg=48, lon_deg=-123)
        link.route = "local"
        link.target, link.pad = 60, 1.05

    def heartbeat(self, mode, system=1, component=1):
        tx = M.MAVLink(None, srcSystem=system, srcComponent=component)
        packet = tx.heartbeat_encode(1, 12, 129, (mode << 24) | (4 << 16), 4).pack(tx)
        link = self.link
        link.g = Mock()
        link.g.recv.side_effect = [packet, BlockingIOError()]
        link.gs.parse_buffer = M.MAVLink(None).parse_buffer
        link.ground()

    def test_mode_and_source(self):
        for mode, system, comp in [(3,1,1), (5,1,1), (6,1,1), (4,2,1), (4,1,2)]:
            self.heartbeat(mode, system, comp)
            self.link.checked = 3
            self.assertFalse(self.link.ready())
        self.heartbeat(4)
        self.assertFalse(self.link.ready())
        self.link.checked = 3
        self.assertTrue(self.link.ready())
        self.link.seq = 1
        self.assertFalse(self.link.ready())

    def test_mission(self):
        link = self.link
        self.heartbeat(4)
        self.assertFalse(link.ready())
        for seq, (cmd, n, e, r) in enumerate(mission("local")):
            x, y = link.coords(n, e)
            item = SimpleNamespace(seq=seq, command=cmd, x=x, y=y, frame=3,
                                   z=55, param3=r)
            with self.assertRaises(RuntimeError):
                link.verify_item(item)
            item.z = 58.95
            link.verify_item(item)
            self.assertEqual(link.ready(), seq == 2)

    def test_laps(self):
        angles = np.arange(721)
        for laps in (1, 2):
            a = angles[:360 * laps + 1]
            _, second, count = orbit_crossings(a, a, dict(turn_deg=a[-1]))
            self.assertEqual(laps, count)
            self.assertEqual(second is None, laps == 1)
        with self.assertRaises(ValueError):
            orbit_crossings(angles, angles, dict(turn_deg=360, planned_laps=2))
