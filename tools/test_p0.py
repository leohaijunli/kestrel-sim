"""Offline PX4 launcher, protocol and aggregation checks. No vehicle or socket required."""
import csv
import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch, call

from pymavlink.dialects.v20 import common as mav
from px4_box60 import route
from ulog_align import check_coverage, logged_box_route
import numpy as np
import quickstart
from repeat_flights import run_trials
from flight_report import assess, box_error, orbit_delay
import sitl
from x500_perf import continuous_orbit as orbit


HOME = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)


class TempTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()


class LauncherTests(TempTests):
    def test_source_setup_accepts_built_in_demos_only_in_direct_mode(self):
        from config_gui import DEFAULT_CONFIG_PATH, normalize, validate
        cfg = normalize(json.loads(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8-sig")))
        self.assertEqual(validate(cfg), [])
        vehicle = cfg["vehicles"][0]
        for name in (None, "sweep", "orchard", "orchard100", "box60"):
            with self.subTest(name=name):
                vehicle["demo_mission"] = name
                self.assertEqual(validate(cfg), [])
        vehicle["demo_mission"] = "unknown"
        self.assertTrue(any("demo_mission" in err for err in validate(cfg)))
        vehicle.update(demo_mission="orchard100", input_mode="hil")
        self.assertTrue(any("requires input_mode" in err for err in validate(cfg)))

    def test_default_only_checks_and_headless_flies_once(self):
        with patch.dict(os.environ, {}, clear=True), patch("sitl.check", return_value=[]), \
                patch("sitl.x500") as x500, patch("sitl.wing") as wing, \
                patch("repeat_flights.main", return_value=0) as repeat:
            for model in ("x500", "kestrel-e"):
                self.assertEqual(sitl.main("sitl", [model, "--px4", "."]), 0)
            x500.assert_not_called()
            wing.assert_not_called()
            repeat.assert_not_called()
            self.assertEqual(sitl.main("sitl", ["x500", "--px4", ".", "--headless"]), 0)
            flags = repeat.call_args.args[0]
            self.assertEqual(flags[flags.index("--runs")+1], "1")
            self.assertIn(str(sitl.default_project()), flags)
            repeat.assert_called_once()

    def test_quickstart_modes(self):
        px = self.tmp / "bin/px4"
        px.parent.mkdir()
        px.touch()
        with patch.dict(os.environ, {}, clear=True), patch("quickstart.sys.platform", "linux"), \
                patch("quickstart.sys.version_info", (3, 12)), \
                patch("quickstart.ensure_runtime", return_value="python"), \
                patch("quickstart.subprocess.call", return_value=0) as launch:
            for options, mode in [([], "doctor"), (["--headless"], "repeat"),
                                  (["--headless", "--check"], "doctor"),
                                  (["--external-qgc"], "sitl")]:
                self.assertEqual(quickstart.main(["--px4", str(self.tmp), *options]), 0)
                self.assertEqual(launch.call_args.args[0][3], mode)


    def test_default_site_and_manual_controls(self):
        with patch.dict(os.environ, {}, clear=True), patch("sitl.check", return_value=[]), \
                patch("sitl.x500") as simulator, patch("flight_report.generate", return_value=dict(issues=[])):
            self.assertEqual(sitl.main("sitl", ["x500", "--px4", ".", "--external-qgc",
                                                "--out", str(self.tmp / "flight")]), 0)
            args = simulator.call_args.args[0]
            self.assertEqual(args.home, HOME)
            self.assertTrue(args.continuous_orbit and args.finish_on_land)
            self.assertEqual(sitl.box_plan(args.home)["mission"]["plannedHomePosition"][:2], [48.55614, -123.38194])
            with patch("sitl.check", return_value=[]) as check:
                self.assertEqual(sitl.main("doctor", ["x500", "--px4", ".",
                    "--home-from", str(sitl.ROOT / "config/x500_px4_gps.json"), "--no-continuous-orbit"]), 0)
                args = check.call_args.args[0]
                self.assertAlmostEqual(args.home["lat_deg"], 47.3979711, places=6)
                self.assertFalse(args.continuous_orbit)

    def test_missing_dependency_is_actionable(self):
        with patch("sitl.importlib.import_module", side_effect=ImportError("missing")):
            with self.assertRaisesRegex(ImportError, "jsbsim.*quickstart"):
                sitl.check_dependencies()

    def test_publication_clock_rejected_only_if_explicitly_required(self):
        build = self.tmp
        for f in ("bin/px4", "bin/px4-simulator_mavlink", "sim", "etc/init.d-posix/airframes/4001_x500",
                  "etc/init.d-posix/px4-rc.mavlinksim", "src/lib/version/build_git_version.h"):
            (build / f).parent.mkdir(parents=True, exist_ok=True)
            (build / f).touch(mode=0o755)
        (build / f).write_text('#define PX4_GIT_TAG_STR "v1.18.0"\n')
        args = NS(px4=build, model="x500", sim=build / "sim", qgc=None)
        with patch("sitl.check_dependencies"), patch("sitl.libraries"), patch("sitl.port_available"):
            sitl.check(args)
            self.assertEqual(args.stamp, "publication")
            args.require_source_stamp = True
            with self.assertRaisesRegex(ValueError, "patched PX4"):
                sitl.check(args)
            (build / "bin/px4").write_bytes(b"KESTREL_SOURCE_STAMP\0")
            with patch.dict(os.environ, KESTREL_SOURCE_STAMP="1"):
                sitl.check(args)
                self.assertEqual(args.stamp, "source_requested")

    def test_takeoff_starts_one_helper_and_never_arms(self):
        sim, px, helper = Mock(pid=1), Mock(pid=2), Mock(returncode=0)
        sim.poll.side_effect = [None]*5 + [0]
        sim.returncode = 0
        px.poll.return_value = None
        helper.poll.return_value = 0
        args = NS(studio_pipe=True, qgc=None, continuous_orbit=True, finish_on_land=True,
                  model="x500")
        session = sitl.Session(self.tmp, args)
        log = self.tmp / "px.log"
        seq = iter(["", "", "Takeoff detected", "Takeoff detected", "Disarmed by landing"])
        def update(*_):
            log.write_text("Simulator connected\nStartup script returned successfully\n" + next(seq))
        with patch("sitl.start", return_value=helper) as start, patch("sitl.check_stop", side_effect=update):
            sitl.supervise(args, self.tmp, session, sim, px, {})
        start.assert_called_once()
        self.assertIn("--verify-box60", start.call_args.args[0])
        self.assertEqual(session.data["orbit"], "complete")

    def test_failed_helper_returns_control_or_stops_headless(self):
        for headless in (True, False):
            sim, px, helper = Mock(pid=1, returncode=0), Mock(pid=2), Mock(returncode=1)
            sim.poll.side_effect = [None, None, 0]
            px.poll.return_value = None
            helper.poll.return_value = 1
            args = NS(studio_pipe=False, qgc=None, continuous_orbit=True, finish_on_land=True,
                      headless=headless, model="x500")
            session = sitl.Session(self.tmp, args)
            (self.tmp / "px.log").write_text("Simulator connected\nStartup script returned successfully\nTakeoff detected")
            with patch("sitl.start", return_value=helper), patch("sitl.check_stop"), patch("sitl.terminate"):
                if headless:
                    with self.assertRaisesRegex(RuntimeError, "Orbit helper failed"):
                        sitl.supervise(args, self.tmp, session, sim, px, {})
                else:
                    sitl.supervise(args, self.tmp, session, sim, px, {})
                    self.assertIn("orbit_error", session.data)
            self.assertEqual(session.data["orbit"], "failed")

    def test_wsl_failure_never_starts_another_process(self):
        with patch("quickstart.shutil.which", return_value="wsl.exe"), patch("quickstart.subprocess.call") as start, \
                patch("quickstart.subprocess.run", return_value=NS(returncode=1, stdout="Wsl/E_ACCESSDENIED".encode("utf-16-le"), stderr=b"")):
            with self.assertRaisesRegex(RuntimeError, "E_ACCESSDENIED"):
                quickstart.windows(["--check"], "Ubuntu-24.04")
            start.assert_not_called()

    def test_wsl_windows_paths_and_spaces(self):
        replies = [NS(returncode=0, stdout=r, stderr=b"") for r in
                   (b"6.6-microsoft-standard-WSL2", b"/mnt/c/test drive/x.json", b"/mnt/c/src/tools/kestrel.py")]
        with patch("quickstart.shutil.which", return_value="wsl.exe"), patch("quickstart.subprocess.call", return_value=0) as start, \
                patch("quickstart.subprocess.run", side_effect=replies):
            quickstart.windows(["--home-from", r"C:\test drive\x.json", "--px4", "/linux"], "Ubuntu-24.04")
        self.assertEqual(start.call_args.args[0][-4:], ["--home-from", "/mnt/c/test drive/x.json", "--px4", "/linux"])

    def test_studio_mapping_keeps_manual_ownership(self):
        build = self.tmp / "build"
        (build / "bin").mkdir(parents=True)
        (build / "bin/px4").touch()
        (self.tmp / "sitl.log").touch()
        (self.tmp / "home.json").write_text(json.dumps(dict(home=HOME)))
        with patch("quickstart.sys.platform", "linux"), patch("quickstart.sys.version_info", (3, 12)), \
                patch.object(quickstart.os, "uname", create=True, return_value=NS(release="microsoft-standard-WSL2")), \
                patch("quickstart.subprocess.check_output", return_value=self.tmp.as_posix()), \
                patch("quickstart.ensure_runtime", return_value="python"), \
                patch("quickstart.subprocess.call", return_value=0) as launch:
            args = ["x500", "--studio-run", r"C:\Run", "--px4", str(build), "--external-qgc", "--continuous-orbit"]
            launch_args = ["quickstart", *args]
            with patch("quickstart.sys.argv", launch_args):
                self.assertEqual(quickstart.main(args), 0)
                cmd = launch.call_args.args[0]
                for flag in ["sitl", "--diagnostics", "--studio-pipe", "--continuous-orbit", "--external-qgc"]:
                    self.assertIn(flag, cmd)
                self.assertEqual(cmd.count("--out"), 1)
                self.assertNotIn("repeat", cmd)
                (self.tmp / "studio-stop").touch()
                self.assertEqual(quickstart.main(args), 130)
                launch.assert_called_once()


class MockLink:
    """Real MAVLink message types, in-process input queue and captured sends."""
    def __init__(self, messages):
        self.mav = Mock()
        self.messages = iter(messages)
        self.close = Mock()
        self.encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.decoder = mav.MAVLink(None)

    def recv_match(self, type, **kwargs):
        msg = next(self.messages)
        if msg.get_type() != type:
            raise AssertionError(f"Expected {type}, got {msg.get_type()}")
        return self.decoder.decode(bytearray(msg.pack(self.encoder)))


class OrbitTests(TempTests):
    def setUp(self):
        super().setUp()
        self.lat, self.lon = HOME["lat_deg"], HOME["lon_deg"]
        self.items = [mav.MAVLink_mission_item_int_message(*item) for item in route(self.lat, self.lon)]

    def test_wrong_waypoint_with_correct_count_denied(self):
        self.items[26].x += 120
        link = MockLink([mav.MAVLink_mission_count_message(253, 191, 31), *self.items])
        with self.assertRaisesRegex(RuntimeError, "seq 26"):
            orbit.verify_plan(link, list(route(self.lat, self.lon)))
        link.mav.command_int_send.assert_not_called()
        link.mav.mission_ack_send.assert_called_once_with(1, 1, 1)

    def test_no_resume_after_override_or_mission_change(self):
        for state, failsafe, mission in [(4, False, 22), (21, True, 22), (21, False, 23)]:
            ctl = Mock(side_effect=[
                f"nav_state: {state}\narmed_time: 11\narming_state: 2\nfailsafe: {failsafe}\ngcs_connection_lost: False",
                f"seq_total: 31\nseq_current: 2\nvalid: True\nfailure: False\nmission_id: {mission}"])
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                orbit.guard(ctl, 21, 2, ("11", "22"))

    def test_full_orbit_and_once_only_resume(self):
        self.simulate_orbit(False)

    def test_leave_and_reenter_orbit_blocks_resume(self):
        self.simulate_orbit(True)

    def simulate_orbit(self, interrupt):
        positions = []
        for i in range(103):
            a = i*math.tau/100
            positions.append(mav.MAVLink_local_position_ned_message(i*100, 30*math.sin(a),
                             30*(1-math.cos(a)), -60, 3.8, 0, 0))
        link = MockLink([
            mav.MAVLink_home_position_message(485561400, -1233819400, 19350, 0, 0, 0, [1,0,0,0], 0, 0, 0),
            mav.MAVLink_mission_count_message(253, 191, 31), *self.items,
            mav.MAVLink_mission_current_message(2), mav.MAVLink_command_ack_message(34, 0),
            *positions])
        states, indices = iter([3, 3]), iter([0])
        epochs = iter([10, 10, 20])
        def read(command, topic, *rest):
            if command == "commander":
                return ""
            if topic == "mission":
                return "current_seq: 26"
            if topic == "vehicle_status":
                return f"nav_state: {next(states, 21)}\nnav_state_timestamp: {next(epochs, 30 if interrupt else 20)}\narming_state: 2\narmed_time: 55000\nfailsafe: False\ngcs_connection_lost: False"
            return f"valid: True\nfailure: False\nseq_total: 31\nseq_current: {next(indices, 2)}\nmission_id: 123"
        ctl = Mock(side_effect=read)
        original = link.recv_match
        def recv(type, **kwargs):
            if type == "MISSION_CURRENT" and link.mav.mission_set_current_send.called:
                return None
            return original(type, **kwargs)
        link.recv_match = recv
        with patch.object(orbit.mavutil, "mavlink_connection", return_value=link):
            if interrupt:
                with self.assertRaisesRegex(RuntimeError, "mode transition"):
                    orbit.fly_circle(ctl, self.lat, self.lon, self.tmp / "orbit-evidence.json", verify=True)
                link.mav.mission_set_current_send.assert_not_called()
                self.assertNotIn(call("commander", "mode", "auto:mission"), ctl.call_args_list)
                return
            result = orbit.fly_circle(ctl, self.lat, self.lon, self.tmp / "orbit-evidence.json", verify=True)
        self.assertEqual(result["verified_mission_id"], 123)
        self.assertGreaterEqual(orbit_delay(result), 0)
        self.assertEqual(len(link.mav.mission_request_int_send.call_args_list), 31)
        link.mav.mission_set_current_send.assert_called_once_with(1, 1, 26)
        self.assertEqual(ctl.call_args_list[-1], call("commander", "mode", "auto:mission"))
        link.close.assert_called_once()


class ReportTests(TempTests):
    def test_failed_analysis_preserves_complete_previous_report(self):
        from flight_report import generate
        old = {"aligned.json": "old data", "aligned_50hz.csv": "old csv",
               "summary.json": "old summary", "report.html": "old page"}
        for name, value in old.items():
            (self.tmp / name).write_text(value)
        def fail(run, stage):
            (stage / "aligned.json").write_text("new")
            raise ValueError("bad orbit evidence")
        with patch("flight_report._render", side_effect=fail), self.assertRaises(ValueError):
            generate(self.tmp, self.tmp)
        self.assertEqual({p.name: p.read_text() for p in self.tmp.iterdir()}, old)

    def test_failed_publish_rolls_back_partial_write(self):
        from flight_report import publish
        stage = self.tmp / "stage"
        stage.mkdir()
        names = ["aligned_50hz.csv", "aligned.json", "summary.json", "report.html"]
        for name in names:
            (self.tmp / name).write_text("old")
            if name != "summary.json":
                (stage / name).write_text("new")
        with self.assertRaises(FileNotFoundError):
            publish(stage, self.tmp)
        self.assertFalse((self.tmp / ".debrief-backup").exists())
        for name in names:
            self.assertEqual((self.tmp / name).read_text(), "old")


    def test_raw_clock_gap_duplicates_and_edges(self):
        t = np.arange(0, 40_000_001, 50_000)
        self.assertEqual(check_coverage("truth", t, 0, t[-1])["max_gap_ms"], 50)
        for broken in (np.delete(t, np.s_[50:650]), np.insert(t, 10, t[10]), t[::-1], t[4:], t[:-4]):
            with self.assertRaises(ValueError):
                check_coverage("truth", broken, 0, t[-1])

    def test_discrete_geometry_and_order(self):
        items = list(route(HOME["lat_deg"], HOME["lon_deg"]))[2:]
        data = dict(timestamp=np.arange(len(items)), sequence_current=[i[2] for i in items],
                    nav_cmd=[i[4] for i in items], altitude_is_relative=[True]*len(items),
                    latitude=[i[-3]/1e7 for i in items], longitude=[i[-2]/1e7 for i in items],
                    altitude=[i[-1] for i in items])
        u = Mock()
        u.get_dataset.return_value.data = data
        self.assertTrue(logged_box_route(u, HOME, 0, 40))
        for field, value in (("latitude", 0), ("altitude", 40), ("sequence_current", 8), ("nav_cmd", 22)):
            original = data[field][3]
            data[field][3] = value
            self.assertFalse(logged_box_route(u, HOME, 0, 40))
            data[field][3] = original

    def test_same_length_without_evidence_is_generic(self):
        a = json.loads((sitl.ROOT / "reports/sitl-093/traces/k1/aligned.json").read_text())
        a["mission"] = dict(ids=[12], counts=[31], valid=True, failed=False, finished=True)
        metrics, issues = assess(a, [(0, 0, 0, 0, 0)], {}, {})
        self.assertTrue(issues)
        self.assertNotIn("box_m", metrics)


    def test_verified_box_requires_matching_flight_and_complete_turn(self):
        root = sitl.ROOT / "reports/sitl-093/traces/k1"
        a = json.loads((root / "aligned.json").read_text())
        a["mission"] = dict(ids=[12], counts=[31], valid=True, failed=False, finished=True)
        evidence = json.loads((root / "orbit-evidence.json").read_text())
        evidence.update(verified_mission_id=12, orbit_epoch_us=a["phases"][1]["start_us"])
        launch = {"continuous_orbit": True}
        pts = [(t, 0, 0, 60, 0) for t in np.arange(0, a["primary_window"]["duration_s"], .02)]
        metrics, issues = assess(a, pts, evidence, launch)
        self.assertEqual(issues, [])
        self.assertIn("box_m", metrics)
        stale = dict(evidence, orbit_epoch_us=evidence["orbit_epoch_us"] - 1_000_000)
        self.assertNotIn("box_m", assess(a, pts, stale, launch)[0])
        next(e for e in evidence["events"] if e["event"] == "orbit_complete")["progress_deg"] = 12
        self.assertTrue(assess(a, pts, evidence, launch)[1])

    def test_box_geometry_and_historical_switch_intervals(self):
        self.assertEqual(box_error(2, -80), 0)
        self.assertEqual(box_error(123, -84), 5)
        path = sitl.ROOT / "reports/sitl-093/traces"
        for tag, want in [("k1", 904.711636), ("k2", 111.51307)]:
            ev = json.loads((path / tag / "orbit-evidence.json").read_text())
            self.assertAlmostEqual(orbit_delay(ev), want)

    def test_aborted_orbit_is_not_a_pass(self):
        a = json.loads((sitl.ROOT / "reports/sitl-093/traces/k1/aligned.json").read_text())
        a["mission"] = dict(ids=[3787699665], counts=[31], valid=True, failed=False, finished=True)
        pts = [(0, 0, 0, 0, 0), (a["primary_window"]["duration_s"], 0, 0, 0, 0)]
        metrics, issues = assess(a, pts, {"error": "interrupted"}, {"continuous_orbit": True})
        self.assertTrue(issues)
        self.assertNotIn("resume_ms", metrics)

    def test_twenty_driver_calls_with_failures_and_duplicates(self):
        def trial(folder):
            n = int(folder.name.split("-")[-1])
            if n == 4:
                raise RuntimeError("no heartbeat")
            return dict(home=HOME, mission=dict(ids=[12]), px4="p", stamp="publication",
                        ulog_sha256=str(1 if n == 5 else n), metrics=dict(box_m=.4), issues=[])
        self.assertEqual(run_trials(self.tmp, 20, trial), 1)
        data = json.loads((self.tmp / "batch.json").read_text())
        self.assertEqual((data["completed"], data["passed"], data["failed"]), (20, 18, 2))
        self.assertEqual(data["statistics"]["box_m"]["n"], 18)
        self.assertEqual(data["statistics"]["box_m"]["sd"], 0)
        with (self.tmp / "batch.csv").open() as source:
            self.assertEqual(len(list(csv.DictReader(source))), 20)

    def test_interruption_preserves_history(self):
        with self.assertRaises(KeyboardInterrupt):
            run_trials(self.tmp, 20, Mock(side_effect=KeyboardInterrupt))
        self.assertEqual(json.loads((self.tmp / "batch.json").read_text())["failed"], 1)
