"""Regression checks for the frozen X500 analysis. No simulators required."""

from pathlib import Path
import tempfile
import unittest

import numpy as np

from analyze import (yaw_edges, coupling_balance, crossing, deceleration, derive, gate, horizontal_balance,
                     motor_test, relative, static_test, stats, tilt_balance, verify, vertical_balance)
from common import (COMMAND, HERE, MOTORS, STATE, TIME, WRENCH, commands, digest,
                    load_plan, pair, save, trace)


PLAN = load_plan(HERE / "plan.json")


class MetricsTest(unittest.TestCase):
    def test_reversal_gates(self):
        case = PLAN["cases"]["D06"]
        dr = np.sign(commands(case)[:, 0].astype(float) - commands(case)[:, 2])
        g = dict(dr=dr)
        self.assertTrue(all(x["passed"] for x in yaw_edges(PLAN, case, g, g)))
        for delay, label in [(2, "zero"), (6, "zero_found")]:
            k = dict(dr=np.roll(dr, delay))
            failed = [x["metric"] for x in yaw_edges(PLAN, case, k, g) if not x["passed"]]
            self.assertIn("edge141/peak", failed)
            self.assertIn("edge261/" + label, failed)

    def test_signed_error_and_reference_span(self):
        a = stats(np.array([1., 2., 2.]), np.array([0., 2., 4.]), np.array([.004, .008, .012]))
        self.assertAlmostEqual(a["bias"], -1/3)
        self.assertAlmostEqual(a["rmse"], (5/3)**.5)
        self.assertAlmostEqual(a["p95"], 1.9)
        self.assertAlmostEqual(a["nrmse_pct"], 25*(5/3)**.5)
        self.assertEqual((a["peak_s"], a["k_at_peak"], a["g_at_peak"]), (.012, 2, 4))

    def test_inclusive_gates_and_no_excitation(self):
        self.assertTrue(gate("r", 10, 10)["passed"])
        self.assertFalse(gate("r", np.nextafter(10., np.inf), 10)["passed"])
        span_zero = stats(np.zeros(2), np.ones(2), np.arange(2))["nrmse_pct"]
        for invalid in (np.nan, np.inf, span_zero):
            with self.assertRaises(ValueError):
                gate("dr", invalid, 10)
        with self.assertRaises(ValueError):
            relative(0, 0)
        self.assertAlmostEqual(relative(-1.1, -1), 10)

    def test_step_brackets_at_edge_in_both_directions(self):
        step = np.array([300., 600., 900., 880.])
        self.assertAlmostEqual(crossing(step, 300, 900, .1, 4), .8)
        self.assertAlmostEqual(crossing(1200-step, 900, 300, .9, 4), 7.2)
        for y in (step[:2], step[2:]):
            with self.assertRaises(ValueError):
                crossing(y, 300, 900, .9, 4)

    def test_timing_uses_wider_bound_and_keeps_force_delay(self):
        case = PLAN["cases"]["D02"]
        speed = commands(case)[:, 0].astype(float)
        speed[120:130] = np.linspace(300, 900, 11)[1:]
        speed[220:240] = np.linspace(900, 300, 21)[1:]
        k = {f"w{i}": speed for i in range(4)} | {f"t{i}": speed**2 for i in range(4)}
        g = {s: (np.r_[0, v[:-1]] if s.startswith("t") else v) for s, v in k.items()}
        rows, gates = motor_test(PLAN, case, k, g)
        self.assertEqual(len(gates), 16)
        self.assertEqual([r["limit_ms"] for r in rows], [4.]*4 + [6.4]*4)
        self.assertTrue(all(x["passed"] for x in gates))
        np.testing.assert_allclose([r["thrust50_diff_ms"] for r in rows], -4.)
        k["w3"] = commands(case)[:, 3]
        _, gates = motor_test(PLAN, case, k, g)
        self.assertEqual([x["metric"] for x in gates if not x["passed"]], ["rise/M4", "fall/M4"])

    def test_static_tail_and_reaction_sign(self):
        case = PLAN["cases"]["D01"]
        thrust = commands(case)**2*1e-5
        g = dict(thrust=thrust.sum(axis=1), reaction=thrust @ np.array([1., 1., -1., -1.]))
        g.update({f"t{i}": t for i, t in enumerate(thrust.T)})
        k = {s: x.copy() for s, x in g.items()}
        k["thrust"][99] += 100  # step 100 precedes the first plateau's 101..120 window
        k["t0"][100:120] *= 1.051
        k["reaction"][600:620] *= -1
        rows, gates = static_test(PLAN, case, k, g)
        self.assertEqual(len(gates), 41)
        self.assertEqual([x["metric"] for x in gates if not x["passed"]],
                         ["all/200/t0", "M1/reaction_sign_errors"])
        k["reaction"][600:620] *= -1.1
        self.assertIn("M1/reaction", [x["metric"] for x in static_test(PLAN, case, k, g)[1] if not x["passed"]])
        self.assertIsNone(next(row for row in rows if row["channel"] == "reaction")["relative_pct"])

    def test_velocity_difference_and_average_deceleration(self):
        case = PLAN["cases"]["D08"]
        n = 150
        d = {s: np.zeros(n) for s in STATE}
        d.update(ve=8 - .004*np.arange(1, n+1), h=np.full(n, 60), fy=np.full(n, -2.), fx=np.zeros(n),
                 thrust=np.zeros(n))
        derive(d, PLAN, case)
        np.testing.assert_allclose(d["ae"], -1)
        forces = horizontal_balance(PLAN, "D08", (d, d), (2., 2.))
        self.assertAlmostEqual(forces["g_disc_decel"], 1.)
        self.assertAlmostEqual(forces["k_remainder_decel"], 0.)
        k = {s: x.copy() for s, x in d.items()}
        k["ve"][[38, 40, 118, 120]] = 100
        k["fy"][[39, 120]] = 100
        values, gates = deceleration(PLAN, "D08", k, d)
        self.assertAlmostEqual(values["k_decel"], 1.)
        self.assertEqual(values["k_drag"], -2.)
        self.assertTrue(gates[0]["passed"])
        k["ve"][119] += .08
        self.assertFalse(deceleration(PLAN, "D08", k, d)[1][0]["passed"])

    def test_cross_axis_moment_signs(self):
        def constant(x):
            return np.full(150, x)

        d = dict(fx=constant(-3.), fy=constant(-2.), mx=constant(-.23), my=constant(.28))
        for name, lever in (("D07", -.2), ("D08", .3)):
            z = coupling_balance(PLAN, name, (d, d), .1, .01)
            self.assertAlmostEqual(z["g_lever_nm"], lever)
            self.assertAlmostEqual(z["k_residual_rms_nm"], 0.)

    def test_vertical_decomposition_closes_with_distinct_gravities(self):
        t = np.arange(1, 41) * .004
        pair_data = []
        for gravity, offset in ((9.81, .02), (9.8, 0.)):
            velocity = -gravity*t
            pair_data.append(dict(time_s=t, thrust=0*t, vd=-velocity, vz=velocity, az=0*t-gravity,
                                  dh=np.cumsum(velocity)*.004+offset))
        with tempfile.TemporaryDirectory() as tmp:
            z = vertical_balance(.004, *pair_data, (1., 1.), Path(tmp))
            data = np.loadtxt(Path(tmp)/"vertical_balance.csv", delimiter=",", skiprows=1)
        np.testing.assert_allclose(data[:, 2:].sum(axis=1), data[:, 1], atol=1e-12)
        self.assertAlmostEqual(z["final_gravity_m"], -.01*.004**2*40*41/2)
        self.assertAlmostEqual(z["final_position_m"], .02)
        self.assertAlmostEqual(z["final_remainder_m"], 0.)

    def test_rotor_inertia_uses_start_angle_and_angular_velocity(self):
        # Two opposed rotors, each with Iy - Ix = 0.5. At step 2 both
        # contribute to Ixx; Ixx-dot = pi/4 and the start rate is 1.
        omega = np.pi/4
        rotors = [(i, sign, 10., .5, 1., 1.5) for i, sign in enumerate((1, -1))]
        g = {s: np.zeros(2) for s in ("p", "q", "r", "mx", "dp")}
        g.update(w0=np.full(2, 10*omega), w1=np.full(2, 10*omega), p=np.ones(2), time_s=np.array([1., 2.]))
        g["mx"][1] = omega
        k = {"dp": np.array([0., omega/2])}
        with tempfile.TemporaryDirectory() as tmp:
            z = tilt_balance(1., 1, "D04", (k, g), np.array([2., 3., 5.]), rotors, Path(tmp))
            row = np.loadtxt(Path(tmp)/"D04_inertia.csv", delimiter=",", skiprows=1)[1]
        self.assertAlmostEqual(row[1], 2.5)
        self.assertAlmostEqual(row[2], omega)
        self.assertAlmostEqual(z["max_abs_ixy"], 0.)
        self.assertAlmostEqual(z["max_abs_spin"], 0.)
        self.assertAlmostEqual(z["unexplained_rms"], 0.)
        self.assertAlmostEqual(z["g_moving_rms"], 0.)


class EvidenceTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_frozen_plan_and_invalid_commands(self):
        self.assertEqual(sum(len(commands(c)) for c in PLAN["cases"].values()), 5310)
        path = self.root / "plan.json"
        save(path, PLAN | {"dt_s": .008})
        with self.assertRaisesRegex(ValueError, "frozen"):
            load_plan(path)
        for row in ([1, 0, 0, 0, 1001], [0, 0, 0, 0, 0], [10, 0, 0, 0], [2, 0, 0, 0, -1]):
            with self.assertRaises(ValueError):
                commands({"segments": [[20, 0, 0, 0, 0], row]})

    def test_raw_evidence_change_aborts_before_scoring(self):
        raw = self.root / "raw"
        raw.mkdir()
        plan = raw / "plan.json"
        plan.write_bytes((HERE / "plan.json").read_bytes())
        save(self.root / "manifest.json", dict(plan_sha256=digest(plan), raw_sha256={"plan.json": digest(plan)}))
        with plan.open("ab") as stream:
            stream.write(b" ")
        with self.assertRaisesRegex(ValueError, "evidence changed"):
            verify(self.root)
        plan.unlink()
        with self.assertRaisesRegex(ValueError, "plan.json"):
            verify(self.root)

    def test_nonfinite_or_invalid_steps(self):
        path = self.root/"steps.csv"
        for end in ("1,0", "3,0", "2,nan", "2,inf", ""):
            path.write_text("step,w0\n1,0\n" + end + "\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                trace(path, ["step", "w0"], 2)

    def test_pair_rejects_clock_input_replay_and_bench_motion(self):
        case = dict(fixed=True, segments=[[20, 0, 0, 0, 0], [5, 200, 200, 200, 200]])
        u = commands(case)
        steps = np.arange(1, len(u)+1)
        fields = TIME + COMMAND + MOTORS + STATE
        d = {key: np.zeros(len(u)) for key in fields + WRENCH}
        d.update(step=steps, time_s=.004*steps, h=np.full(len(u), 60.))
        for i in range(4):
            d[f"u{i}"] = d[f"w{i}"] = u[:, i]

        def write(filename, header, changed=None):
            x = np.column_stack([d[key] for key in header]).astype(float)
            if changed:
                x[-1, header.index(changed)] += .01
            np.savetxt(self.root/filename, x, delimiter=",", header=",".join(header), comments="")

        write("commands.csv", ["step", *COMMAND])
        write("kestrel.csv", fields)
        write("jsbsim.csv", fields+WRENCH)
        write("gazebo.csv", fields+WRENCH)
        pair(self.root, PLAN, case)
        for source, ch, reason in (("jsbsim", "r", "diverged"), ("gazebo", "h", "bench moved"),
                                   ("gazebo", "time_s", "clock"), ("gazebo", "u2", "input mismatch"),
                                   ("gazebo", "thrust", "thrust sum")):
            write(source+".csv", fields+WRENCH, ch)
            with self.assertRaisesRegex(ValueError, reason):
                pair(self.root, PLAN, case)
            write(source+".csv", fields+WRENCH)


if __name__ == "__main__":
    unittest.main()
