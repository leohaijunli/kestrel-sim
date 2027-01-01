import unittest
import numpy as np
from fw_metrics import crossing, recovery
from fw_sitl import coords, decode, Flight, qgc_plan
from types import SimpleNamespace
import io
import json
import math
from rail import ROOT


class IntegrationTests(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(
            decode([0, 0, -0.2, 0, 0.7, -0.3, 0.5, 0.1]), [0.7, 0.4, 0.1, -0.2]
        )
        for x in (float("nan"), -1, 1.2):
            with self.assertRaises(ValueError):
                decode([0] * 4 + [x, 0, 0, 0])

    def test_unwrapped_turns(self):
        yaw = np.unwrap(np.deg2rad([89, 180, 270, 2, 88, 92, 180, 270, 1, 95]))
        a = np.rad2deg(yaw - yaw[0])
        np.testing.assert_allclose(
            crossing(a, np.column_stack((a, a)), 360), [360, 360]
        )
        np.testing.assert_allclose(
            crossing(a, np.column_stack((a, a)), 720), [720, 720]
        )

    def test_qgc_plan_uses_local_coordinates_and_home_relative_height(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        items = qgc_plan(cfg, "local")["mission"]["items"]
        self.assertEqual([item["command"] for item in items], [22, 16, 17])
        for item in items:
            self.assertEqual(item["frame"], 6)
            self.assertAlmostEqual(item["params"][-1], 58.95)
        self.assertEqual(items[-1]["params"][2], 90)
        self.assertEqual(items[-1]["params"][4:6],
                         [n / 1e7 for n in coords(cfg["home"], -90, 600)])

    def test_default_mission_finishes_on_the_grass_strip(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        plan = qgc_plan(cfg)["mission"]
        self.assertEqual(plan["plannedHomePosition"], [48.55614, -123.38194, 20.16])
        items = plan["items"]
        self.assertEqual([i["command"] for i in items], [22, 16, 19, 16, 16, 16, 16, 21])
        self.assertEqual(items[2]["params"][:4], [32, 1, 90, 1])
        self.assertTrue(all(i["autoContinue"] and i["frame"] == 6 for i in items))
        for i in items[:-1]:
            self.assertAlmostEqual(i["Altitude"], 58.95)
        for item, east in zip(items[-3:], [1160, 935, 185]):
            self.assertEqual(item["params"][4:6], [v / 1e7 for v in coords(cfg["home"], -80, east)])
        self.assertEqual(items[-1]["params"][-1], -1.05)
        self.assertEqual(items[-1]["Altitude"], -1.05)

    def test_stop_on_stale_or_disarmed(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        link = SimpleNamespace(
            armed=True,
            qgc=False,
            k=1,
            reply=996000,
            commands=[0.5, 0, 0, 0],
            seq=0,
            control=io.StringIO(),
            tick=lambda *args: None,
        )
        flight = Flight(cfg["powered"], link)
        state = [0.0] * 9
        with self.assertRaisesRegex(RuntimeError, "timestamp"):
            flight.observe(0, state, 0, None)
        link.reply = 1000000
        flight.observe(0, state, 0, None)
        self.assertEqual(flight.external, link.commands)
        link.armed = False
        with self.assertRaisesRegex(RuntimeError, "disarmed"):
            flight.observe(0, state, 0, None)


class LandingTests(unittest.TestCase):
    def setUp(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        self.link = SimpleNamespace(armed=True, seq=3, route="landing", qgc=True)
        self.flight = Flight(cfg["powered"], self.link)
        self.flight.cruise = 19
        self.flight.angle = math.tau
        self.state = [-80, 135, -.09, 0, -15, .6, 0, 4, 270]
        self.contact = {"contact/unit/WOW": 1, "contact/unit[5]/WOW": 0, "contact/unit[6]/WOW": 0}

    def approach(self):
        self.flight.recover(70, self.state, None)
        self.assertEqual(self.flight.phase, "RETURN")
        self.link.seq = 7
        self.flight.recover(123, self.state, None)
        self.assertEqual(self.flight.phase, "APPROACH")

    def test_premature_exit_and_disarm(self):
        self.flight.angle = math.tau - .001
        with self.assertRaisesRegex(RuntimeError, "before completing"):
            self.flight.recover(65, self.state, None)
        self.link.seq = 2
        self.link.armed = False
        with self.assertRaisesRegex(RuntimeError, "before a stable stop"):
            self.flight.recover(66, self.state, None)

    def test_strike_and_unsafe_touchdown(self):
        self.approach()
        for wing in (5, 6):
            with self.assertRaisesRegex(RuntimeError, "Wingtip strike"):
                self.flight.recover(175, self.state, {**self.contact, f"contact/unit[{wing}]/WOW": 1})
        self.flight.last_vd = 2.1
        with self.assertRaisesRegex(RuntimeError, "Invalid touchdown"):
            self.flight.recover(175, self.state, self.contact)

    def test_rollout_must_stay_on_strip(self):
        self.approach()
        self.flight.recover(175, self.state, self.contact)
        for n, e in [(-80, -.1), (-80, 251), (-111, 135), (-49, 135)]:
            with self.assertRaisesRegex(RuntimeError, "Outside recovery strip"):
                self.flight.recover(176, [n, e, *self.state[2:]], self.contact)

    def test_stable_stop_disarm_and_postflight(self):
        self.approach()
        f = self.flight
        f.recover(175, self.state, self.contact)
        self.assertEqual(f.phase, "ROLLOUT")
        self.state[4:6] = [0, 0]
        f.recover(179, self.state, self.contact)
        self.assertEqual(f.phase, "STOPPED")
        f.recover(179.5, self.state, None)
        self.assertIsNone(f.stopped)
        f.recover(180, self.state, self.contact)
        self.link.armed = False
        with self.assertRaisesRegex(RuntimeError, "before a stable stop"):
            f.recover(180.4, self.state, self.contact)
        f.recover(183, self.state, self.contact)
        self.assertFalse(f.complete)
        f.recover(187, self.state, self.contact)
        self.assertTrue(f.complete)
        self.assertEqual(f.landing_report()["stopped_s"], 180)
        self.link.armed = True
        with self.assertRaisesRegex(RuntimeError, "rearm"):
            f.recover(187.1, self.state, self.contact)


class RecoveryMetricsTests(unittest.TestCase):
    """Cross-check the independent trajectory and PX4 landing evidence."""

    def setUp(self):
        t = np.arange(17, dtype=float)
        self.track = dict(time_s=t, on_ground=t >= 9, armed=t < 12,
                          vn_mps=t * 0, ve_mps=np.where(t < 10, -15., 0.), vd_mps=(t == 8) * .6,
                          roll_deg=t * 0, pitch_deg=t * 0, pos_n_m=t * 0 - 80,
                          pos_e_m=100 + np.maximum(0, 10 - t) * 15)
        # Recovery uses seconds relative to the first sensor timestamp.
        # The full integration test checks the 4 ms sampling interval separately.
        self.controls = dict(sensor_us=(t + 100) * 1e6, seq=np.minimum(7, t))
        self.meta = dict(orbit_exit_s=3, approach_s=7, touchdown_s=9, stopped_s=10,
                         disarm_s=12, aim_ne_m=[-80, 185])
        self.topics = {
            "position_controller_landing_status": dict(flaring=t >= 8),
            "vehicle_land_detected": dict(landed=(t < 1) | (t >= 10)),
            "mission_result": dict(seq_current=self.controls["seq"], seq_total=t * 0 + 8,
                                   finished=t >= 11, valid=t >= 0, failure=t < 0),
            "vehicle_status": dict(arming_state=np.where(t < 12, 2, 1),
                                   latest_disarming_reason=np.where(t < 12, 0, 6)),
        }
        for topic in self.topics.values():
            topic["timestamp"] = self.controls["sensor_us"]

    def get_dataset(self, name):
        return SimpleNamespace(data=self.topics[name])

    def measure(self):
        return recovery(self.track, self.controls, self, self.meta)

    def test_belly_contact_and_landed_are_separate(self):
        result = self.measure()
        self.assertEqual([result[k] for k in ("flare_s", "touchdown_s", "px4_landed_s",
                                              "mission_finished_s", "px4_disarm_s")], [8, 9, 10, 11, 12])
        self.assertEqual(result["rollout_m"], 15)
        self.assertEqual(result["sink_before_contact_mps"], .6)

    def test_missing_or_contradictory_evidence(self):
        for data, key, value, reason in [
            (self.controls, "seq", 3, "sequence"),
            (self.track, "on_ground", 0, "belly contact"),
            (self.track, "pos_e_m", 251, "recovery strip"),
            (self.track, "armed", 1, "disarm"),
            (self.track, "ve_mps", -1, "stable stop"),
            (self.topics["position_controller_landing_status"], "flaring", 0, "PX4 flare"),
            (self.topics["mission_result"], "failure", 1, "mission finish"),
            (self.topics["vehicle_status"], "latest_disarming_reason", 2, "events disagree"),
        ]:
            with self.subTest(key=key):
                before = data[key]
                data[key] = np.full_like(before, value)
                with self.assertRaisesRegex(ValueError, reason):
                    self.measure()
                data[key] = before


if __name__ == "__main__":
    unittest.main()
