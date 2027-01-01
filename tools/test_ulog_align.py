"""Unit tests for tools/ulog_align.py and v0.9.3 dual-backend alignment helpers."""

import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ulog_align as ua  # noqa: E402


class FakeDataset:
    def __init__(self, data):
        self.data = {k: np.asarray(v) for k, v in data.items()}


class FakeULog:
    def __init__(self, datasets, params=None, dropouts=None):
        self._datasets = {k: FakeDataset(v) for k, v in datasets.items()}
        self.initial_parameters = params or {"SYS_AUTOSTART": 4001}
        self.msg_info_dict = {"ver_sw": "935addf1d6bec6e955b155494a52e7eb4b750eb3"}
        self.dropouts = dropouts or []

    def get_dataset(self, name):
        if name not in self._datasets:
            raise KeyError(name)
        return self._datasets[name]


def _lines(*rows):
    return chr(10).join(rows) + chr(10)


class UlogAlignTests(unittest.TestCase):
    def test_quat_euler_and_angle_wrap(self):
        c = math.cos(math.radians(45))
        s = math.sin(math.radians(45))
        r, p, y = ua.quat_to_euler_deg(np.array([c]), np.array([0.0]), np.array([0.0]), np.array([s]))
        self.assertAlmostEqual(float(r[0]), 0.0, places=6)
        self.assertAlmostEqual(float(p[0]), 0.0, places=6)
        self.assertAlmostEqual(float(y[0]), 90.0, places=6)
        diff = ua.angle_diff_deg(np.array([179.0, -179.0]), np.array([-179.0, 179.0]))
        self.assertAlmostEqual(float(diff[0]), -2.0, places=6)
        self.assertAlmostEqual(float(diff[1]), 2.0, places=6)

    def test_arming_history_preserves_denial_and_recovery(self):
        u = FakeULog(
            {
                "vehicle_status": {
                    "timestamp": [10_000_000, 20_000_000, 30_000_000, 50_000_000],
                    "arming_state": [1, 2, 2, 1],
                    "armed_time": [0, 20_000_000, 20_000_000, 0],
                    "latest_disarming_reason": [0, 0, 0, 6],
                    "failsafe": [0, 0, 0, 0],
                    "gcs_connection_lost": [0, 0, 0, 0],
                    "nav_state": [4, 3, 21, 5],
                },
                "vehicle_command": {
                    "timestamp": [15_000_000, 19_500_000],
                    "command": [400, 400],
                    "param1": [1.0, 1.0],
                    "param2": [0.0, 0.0],
                    "source_system": [255, 255],
                    "source_component": [190, 190],
                    "confirmation": [255, 255],
                },
                "vehicle_command_ack": {
                    "timestamp": [15_100_000, 19_600_000],
                    "command": [400, 400],
                    "result": [1, 0],
                    "target_system": [255, 255],
                    "target_component": [190, 190],
                },
            }
        )
        hist = ua.extract_arming_history(u)
        self.assertEqual(hist["denied_attempts"], 1)
        self.assertEqual(hist["accepted_attempts"], 1)
        self.assertEqual(len(hist["intervals"]), 1)
        self.assertEqual(hist["intervals"][0]["disarm_reason"], 6)
        self.assertEqual(hist["intervals"][0]["duration_s"], 30.0)

    def test_detect_layout_and_timebases(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            fw = root / "fw"
            (fw / "flight").mkdir(parents=True)
            (fw / "flight" / "controls.csv").write_text(
                _lines(
                    "time_s,sensor_us,reply_us,seq,throttle,aileron,elevator,rudder",
                    "0.0,100000000,100000000,0,0,0,0,0",
                )
            )
            (fw / "flight" / "flight.csv").write_text(
                _lines(
                    "time_s,vehicle,mode,pos_n_m,pos_e_m,pos_d_m,vn_mps,ve_mps,vd_mps,roll_deg,pitch_deg,yaw_deg,throttle,on_ground,armed,act0,act1,act2,act3,rail_m,rail_accel_mps2,thrust_n,alpha_deg,beta_deg,cl,cd,alt_rel_m",
                    "0.0,Kestrel-E,LOCKED,0,0,-1.05,0,0,0,0,12,90,0,0,1,0,0,0,0,0,0,0,0,0,0,0,1.05",
                    "0.004,Kestrel-E,LOCKED,0,0,-1.05,0,0,0,0,12,90,0,0,1,0,0,0,0,0,0,0,0,0,0,0,1.05",
                )
            )
            (fw / "flight" / "test.ulg").write_bytes(b"ULog")
            layout = ua.detect_layout(fw)
            self.assertEqual(layout["vehicle"], "kestrel-e")
            self.assertEqual(layout["timebase"], "controls_csv_first_sensor_us")
            truth = ua.load_truth(layout)
            self.assertEqual(int(truth["t_us"][0]), 100_000_000)
            self.assertEqual(int(truth["t_us"][1]), 100_004_000)

            gz = root / "gz"
            (gz / "log" / "2027-01-01").mkdir(parents=True)
            (gz / "log" / "2027-01-01" / "run.ulg").write_bytes(b"ULog")
            c = math.cos(math.radians(45))
            s = math.sin(math.radians(45))
            (gz / "truth.csv").write_text(
                _lines(
                    f"1.0,0.0,0.0,0.24,{c},0.0,0.0,{s},100.0",
                    f"1.02,0.1,0.0,0.24,{c},0.0,0.0,{s},100.02",
                )
            )
            gz_layout = ua.detect_layout(gz)
            self.assertEqual(gz_layout["backend"], "Gazebo")
            gz_truth = ua.load_truth(gz_layout)
            self.assertAlmostEqual(float(gz_truth["yaw_deg"][0]), 0.0, places=5)
            self.assertAlmostEqual(float(gz_truth["vn"][0]), 5.0, places=4)

    def test_align_signals_and_saturation(self):
        t_us = np.arange(10_000_000, 12_000_000, 20_000, dtype=np.int64)
        n = len(t_us)
        truth = dict(
            t_us=t_us,
            zero_us=0,
            pos_n=np.linspace(0, 10, n),
            pos_e=np.zeros(n),
            pos_d=np.full(n, -5.0),
            alt_rel=np.full(n, 5.0),
            vn=np.full(n, 5.0),
            ve=np.zeros(n),
            vd=np.zeros(n),
            roll_deg=np.zeros(n),
            pitch_deg=np.zeros(n),
            yaw_deg=np.zeros(n),
            on_ground=np.zeros(n, dtype=int),
            armed=np.ones(n, dtype=int),
        )
        u = FakeULog(
            {
                "vehicle_local_position": {
                    "timestamp_sample": t_us,
                    "x": truth["pos_n"] + 0.1,
                    "y": np.zeros(n),
                    "z": truth["pos_d"] - 0.05,
                    "vx": np.full(n, 5.0),
                    "vy": np.zeros(n),
                    "vz": np.zeros(n),
                    "xy_valid": np.ones(n, dtype=bool),
                    "z_valid": np.ones(n, dtype=bool),
                },
                "vehicle_attitude": {
                    "timestamp_sample": t_us,
                    "q[0]": np.ones(n),
                    "q[1]": np.zeros(n),
                    "q[2]": np.zeros(n),
                    "q[3]": np.zeros(n),
                },
                "vehicle_attitude_setpoint": {
                    "timestamp": t_us,
                    "q_d[0]": np.ones(n),
                    "q_d[1]": np.zeros(n),
                    "q_d[2]": np.zeros(n),
                    "q_d[3]": np.zeros(n),
                },
                "actuator_motors": {
                    "timestamp": t_us,
                    "control[0]": np.r_[np.ones(5), np.full(n - 5, 0.5)],
                    "control[1]": np.full(n, 0.5),
                    "control[2]": np.full(n, 0.5),
                    "control[3]": np.full(n, 0.5),
                },
            }
        )
        res = ua.align_signals(u, truth, 10_000_000, 12_000_000, "x500")
        self.assertAlmostEqual(
            res["estimator_vs_truth"]["position_velocity"]["relative_xy_m"]["rms"], 0.0, places=6
        )
        self.assertAlmostEqual(
            res["estimator_vs_truth"]["attitude"]["yaw_deg"]["rms"], 0.0, places=6
        )
        self.assertAlmostEqual(
            res["actuator_saturation"]["motors"]["any_high_saturation_s"], 0.1, places=5
        )


if __name__ == "__main__":
    unittest.main()
