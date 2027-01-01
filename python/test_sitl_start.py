import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from fw_metrics import orbit_crossings
from fw_sitl import Link, M, mission, qgc_plan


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
                                   z=55, param3=r, autocontinue=1)
            with self.assertRaises(RuntimeError):
                link.verify_item(item)
            item.z = 58.95
            link.verify_item(item)
            self.assertEqual(link.ready(), seq == 2)

    def test_landing_readback_and_wrong_approach(self):
        link = self.link
        link.route = "landing"
        self.heartbeat(4)
        self.assertFalse(link.ready())
        cfg = dict(home=dict(link.home, alt_msl=19.11), rail=dict(cg_height_m=1.05),
                   powered=dict(altitude_m=60))
        items = qgc_plan(cfg)["mission"]["items"]
        for seq, spec in enumerate(items):
            a, b, c, yaw, lat, lon, height = spec["params"]
            item = SimpleNamespace(seq=seq, command=spec["command"], x=round(lat * 1e7),
                                   y=round(lon * 1e7), frame=6, z=height, autocontinue=1,
                                   param1=a, param2=b, param3=c, param4=yaw)
            changes = [dict(autocontinue=0), dict(y=item.y + 100), dict(z=0)]
            if seq == 2:
                changes.extend([dict(param1=1), dict(param2=0), dict(param3=-90), dict(param4=0)])
            if seq == 7:
                changes.extend([dict(command=16), dict(param1=2), dict(param2=1)])
            for change in changes:
                with self.assertRaisesRegex(RuntimeError, "Unexpected PX4 mission item"):
                    link.verify_item(SimpleNamespace(**{**vars(item), **change}))
            link.verify_item(item)
            self.assertEqual(link.ready(), seq == 7)
        link.gs.mission_ack_send.assert_called_once_with(1, 1, 0)

    def test_auto_start_does_not_repeat_after_landing(self):
        link = self.link
        link.k = 50000
        link.armed = link.qgc = False
        link.ack = link.launched = True
        link.g = Mock()
        link.g.recv.side_effect = BlockingIOError()
        link.ground()
        link.gs.heartbeat_send.assert_called_once()
        link.gs.command_long_send.assert_not_called()

    def test_laps(self):
        angles = np.arange(721)
        for laps in (1, 2):
            a = angles[:360 * laps + 1]
            _, second, count = orbit_crossings(a, a, dict(turn_deg=a[-1]))
            self.assertEqual(laps, count)
            self.assertEqual(second is None, laps == 1)
        with self.assertRaises(ValueError):
            orbit_crossings(angles, angles, dict(turn_deg=360, planned_laps=2))

    def test_tangent_exit_only_on_landing_route(self):
        angles = np.arange(404)
        with self.assertRaises(ValueError):
            orbit_crossings(angles, angles, dict(turn_deg=403))
        meta = dict(turn_deg=403, planned_laps=1, landing={})
        self.assertEqual(orbit_crossings(angles, angles, meta), (360, None, 1))
        for angle in (358, 389, 721):
            a = np.arange(angle + 1)
            with self.assertRaises(ValueError):
                orbit_crossings(a, a, meta)
