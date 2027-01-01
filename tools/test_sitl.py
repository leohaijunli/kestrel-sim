import contextlib
import io
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from sitl import ROOT, Session, box_plan, can_restart, check, main, read_home, stamp_mode, supervise, wing
from sitl_runtime import GCS, RELAY, prepare_px4, relay_rc


class DoctorTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("sitl.check_dependencies"))
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        build = root / "build/px4_sitl_default"
        for file in ("etc/init.d-posix/px4-rc.mavlinksim",
                     "etc/init.d-posix/airframes/4001_gz_x500",
                     "src/lib/version/build_git_version.h",
                     "bin/px4", "bin/px4-simulator_mavlink", "sim"):
            path = build / file
            path.parent.mkdir(exist_ok=True, parents=True)
            path.touch(mode=0o755)
        self.args = SimpleNamespace(px4=root, model="x500", qgc=None, sim=build / "sim")
        self.build = build

    @patch("sitl.socket.socket")
    def test_source_directory_and_busy_port(self, sock):
        with patch("sitl.subprocess.run", return_value=SimpleNamespace(stdout="")):
            check(self.args)
            self.assertEqual(self.args.px4, self.build)
            sock.return_value.__enter__.return_value.bind.side_effect = OSError("busy")
            with self.assertRaisesRegex(ValueError, "4560"):
                check(self.args)

    @patch("sitl.subprocess.run")
    def test_missing_library(self, run):
        run.return_value.stdout = "libgz-utils2.so.2 => not found"
        with self.assertRaisesRegex(ValueError, "libgz-utils2"):
            check(self.args)

    def test_wrong_airframe(self):
        self.args.model = "kestrel-e"
        with self.assertRaisesRegex(ValueError, "1032"):
            check(self.args)

    def test_no_launch_on_doctor(self):
        with patch("sitl.check", return_value=[]), patch("sitl.x500") as launch:
            self.assertEqual(main("doctor", ["x500", "--px4", str(self.build)]), 0)
            launch.assert_not_called()


class RouteTests(unittest.TestCase):
    @patch("flight_report.generate", return_value={"issues": []})
    def test_default_and_orbit_only_routes_are_recorded_and_forwarded(self, generate):
        with tempfile.TemporaryDirectory() as tmp, patch("sitl.check", return_value=[]), \
                patch("sitl.subprocess.run") as start, patch("sitl.subprocess.check_output", return_value=b"{}"):
            for route in (None, "local", "north", "east"):
                with self.subTest(route=route):
                    out = Path(tmp) / (route or "default")
                    args = ["kestrel-e", "--px4", tmp, "--out", str(out), "--headless"]
                    if route:
                        args.extend(["--route", route])
                    self.assertEqual(main("sitl", args), 0)
                    launched = json.loads((out / "launch.json").read_text())
                    self.assertEqual(launched["route"], route or "landing")
                    self.assertEqual(start.call_args.args[0][-2:], ["--route", launched["route"]])
                    generate.assert_called_with(out.resolve(), out.resolve())

    def test_route_is_fixed_wing_only(self):
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
            main("sitl", ["x500", "--px4", ".", "--route", "landing"])
        self.assertIn("--route requires kestrel-e", err.getvalue())


class HomeTests(unittest.TestCase):
    def test_shifted_plan(self):
        home = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)
        plan = box_plan(home)["mission"]
        self.assertEqual(plan["plannedHomePosition"][:2], [48.55614, -123.38194])
        self.assertAlmostEqual(plan["plannedHomePosition"][2], 19.35)
        items = plan["items"]
        self.assertEqual(len(items), 31)
        self.assertEqual(items[0]["params"][4:], [48.55614, -123.38194, 60])
        self.assertGreater(items[26]["params"][4], 48.557)
        self.assertLess(items[27]["params"][5], -123.382)
        self.assertEqual(items[-1]["command"], 20)

    def test_invalid_home(self):
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / "invalid.json"
            cfg.write_text('{"home":{"lat_deg":91,"lon_deg":0,"alt_msl":0}}')
            with self.assertRaises(ValueError):
                read_home(cfg)


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("sitl.check_dependencies"))
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.out = self.root / 'Studio run'
        self.build = self.root / 'px4'
        self.preset = ROOT / 'config/powered.json'
        self.rc = self.build / 'etc/init.d-posix/px4-rc.mavlink'
        self.rc.parent.mkdir(parents=True)
        self.rc.write_text('# instance 0\n' + GCS + '\n')
        self.rc.with_name('px4-rc.mavlinksim').write_text('EKF2_MULTI_IMU 3\nSENS_IMU_MODE 0\n')
        self.mock = SimpleNamespace(model='kestrel-e', px4=self.build, qgc=None,
                                    wing_project=self.preset, studio_pipe=True, debug_control=True,
                                    diagnostics=True, route='landing', library=self.root / 'bridge.so')

    def build_px4(self, tag='v1.18.0'):
        header = self.build / 'src/lib/version/build_git_version.h'
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text(f'#define PX4_GIT_TAG_STR "{tag}"\n#define PX4_GIT_VERSION_STR "local"\n')
        frame = self.rc.parent / 'airframes/1032_plane'
        frame.parent.mkdir(exist_ok=True)
        frame.touch()
        bin_dir = self.build / 'bin'
        bin_dir.mkdir(exist_ok=True)
        for module in ['', '-simulator_mavlink', '-mavlink', '-commander', '-ekf2',
                       '-control_allocator', '-navigator', '-fw_mode_manager', '-fw_att_control',
                       '-fw_rate_control', '-fw_lat_lon_control']:
            (bin_dir / ('px4' + module)).touch(mode=0o755)

    def test_only_private_gcs_rc_is_redirected(self):
        original = self.rc.read_bytes()
        env = dict(KESTREL_SITL_DIAGNOSTICS=str(self.out), PX4_SIM_HOSTNAME='unused', PX4_NET_INTERFACE='test')
        etc = prepare_px4(self.build, self.out, env)
        self.assertEqual(self.rc.read_bytes(), original)
        self.assertEqual(env, {'KESTREL_SITL_DIAGNOSTICS': str(self.out)})
        self.assertIn(f'-t 127.0.0.1 -o {RELAY}', (etc / 'init.d-posix/px4-rc.mavlink').read_text())
        self.assertIn('EKF2_MULTI_IMU 0', (etc / 'init.d-posix/px4-rc.mavlinksim').read_text())
        etc = prepare_px4(self.build, self.root / 'plain', {})
        self.assertEqual((etc / 'init.d-posix/px4-rc.mavlink').read_bytes(), original)
        for count in (0, 2):
            self.rc.write_text((GCS + '\n') * count)
            with self.assertRaisesRegex(ValueError, 'GCS link'):
                relay_rc(self.rc)

    def test_x500_logs_both_motor_streams_at_50_hz_in_private_etc(self):
        topics = self.build / 'etc/logging/logger_topics.txt'
        topics.parent.mkdir()
        topics.write_text('vehicle_status 500 0\nactuator_motors 100 0')
        before = topics.read_bytes()
        rel = 'logging/logger_topics.txt'
        etc = prepare_px4(self.build, self.out, {'PX4_SYS_AUTOSTART': '4001'})
        config = (etc / rel).read_text()
        self.assertTrue((etc / rel).read_bytes().startswith(before))
        self.assertEqual(config.splitlines()[-2:], ['actuator_motors 20 0', 'actuator_outputs 20 0'])
        self.assertEqual(topics.read_bytes(), before)
        wing = prepare_px4(self.build, self.root/'wing', {'PX4_SYS_AUTOSTART': '1032'})
        self.assertEqual((wing / rel).read_bytes(), before)

    def test_stamp_is_only_a_capability_hint(self):
        exe = self.root / 'px4-bin'
        with patch.dict(os.environ, {}, clear=True):
            exe.write_bytes(b'plain')
            self.assertEqual(stamp_mode(exe), 'publication')
            exe.write_bytes(b'prefix\0KESTREL_SOURCE_STAMP\0')
            self.assertEqual(stamp_mode(exe), 'source_off')
            os.environ['KESTREL_SOURCE_STAMP'] = '1'
            self.assertEqual(stamp_mode(exe), 'source_requested')

    @patch('sitl.libraries')
    @patch('sitl.port_available')
    def test_doctor_checks_airframe_library_and_owned_ports(self, available, libraries):
        self.build_px4()
        self.out.mkdir()
        args = self.mock
        report = Session(self.out, args)
        with self.assertRaisesRegex(ValueError, 'bridge.so'):
            check(args, report)
        self.assertEqual(report.data['stage'], 'libraries')
        args.library.touch()
        with patch('sitl.ctypes.CDLL', return_value=Mock(spec=['ks_open', 'ks_close'])):
            with self.assertRaisesRegex(ValueError, 'ks_exchange'):
                check(args, report)
        available.assert_not_called()
        with patch('sitl.ctypes.CDLL'):
            check(args, report)
            self.assertIn(RELAY, report.data['ports'])
            self.assertIn(14540, report.data['ports'])
            self.assertNotIn(14550, report.data['ports'])
            args.qgc = self.root / 'QGroundControl'
            args.qgc.touch(mode=0o755)
            check(args, report)
            self.assertIn(14550, report.data['ports'])
            self.assertIn(call(args.qgc, True), libraries.call_args_list)
            self.assertEqual(report.data['stage'], 'checked')
        (self.build / 'bin/px4-fw_att_control').unlink()
        with self.assertRaisesRegex(ValueError, 'fw_att_control'):
            check(args, report)
        self.assertEqual(report.data['stage'], 'px4')

    def test_doctor_records_first_failure_without_launch(self):
        self.build_px4('v1.17.0')
        args = ['kestrel-e', '--diagnostics', '--px4', str(self.build), '--external-qgc',
                '--wing-project', str(self.preset)]
        with patch('sitl.start') as start, contextlib.redirect_stderr(io.StringIO()):
            for case, stage in [('unsupported', 'px4'), ('invalid', 'project')]:
                run = self.root / case
                if case == 'invalid':
                    doc = json.loads(self.preset.read_text())
                    doc['dt'] = .005
                    cfg = self.root / 'invalid.json'
                    cfg.write_text(json.dumps(doc))
                    args[-1] = str(cfg)
                self.assertEqual(main('doctor', [*args, '--out', str(run)]), 1)
                s = json.loads((run / 'session.json').read_text())
                self.assertEqual((s['stage'], s['airframe'], s['qgc']), (stage, 1032, 'external'))
                self.assertIn('error', s)
                self.assertFalse((run / 'launch.json').exists())
                self.assertFalse((run / 'session.tmp').exists())
            start.assert_not_called()

    def test_diagnostics_cannot_fall_through_to_scripted_mission(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for extra in [[], ['--headless'], ['--external-qgc', '--qgc', 'QGC']]:
                with self.assertRaises(SystemExit):
                    main('sitl', ['kestrel-e', '--px4', '.', '--diagnostics', *extra])
            with self.assertRaises(SystemExit):
                main('sitl', ['x500', '--px4', '.', '--wing-project', str(self.preset)])
            self.out.mkdir()
            prior = self.out / 'session.json'
            prior.write_bytes(b'previous flight')
            self.assertEqual(main('sitl', ['x500', '--px4', '.', '--diagnostics', '--studio-pipe',
                                          '--external-qgc', '--out', str(self.out)]), 1)
            self.assertEqual(prior.read_bytes(), b'previous flight')

    def test_wing_host_never_owns_qgc_in_studio(self):
        self.out.mkdir()
        args = self.mock
        for qgc in [None, self.root / 'QGC']:
            args.qgc = qgc
            with patch('sitl.start') as start, patch('sitl.supervise') as supervise_host, \
                    patch('sitl.stop_sim') as stop, patch('sitl.subprocess.check_output', return_value=b'{}'):
                session = Session(self.out, args)
                wing(args, self.out, session)
                cmd, cwd, log, env = start.call_args.args
                self.assertIn(self.out, cmd)
                self.assertEqual(cmd[-4:], ['--config', self.preset, '--studio-pipe', '--external-qgc'])
                self.assertNotIn('--qgc', cmd)
                self.assertEqual((cwd, log), (self.out, 'sim.log'))
                self.assertEqual(env['KESTREL_SITL_DIAGNOSTICS'], str(self.out))
                self.assertEqual(env['KESTREL_DEBUG_DIR'], str(self.out))
                supervise_host.assert_called_once_with(args, self.out, session, start.return_value)
                stop.assert_called_once_with(start.return_value, self.out)

    def test_restart_requires_fresh_managed_snapshot_and_explicit_permission(self):
        path = self.root / 'diagnostics.json'
        for monitor, allow, age, expected in [(False, True, 0.5, True), (True, True, 0, False),
                                              (False, False, 0, False), (False, 1, 0, False),
                                              (False, True, 3, False), (False, True, -3, False)]:
            path.write_text(json.dumps(dict(monitor_only=monitor, qgc_restart_allowed=allow)))
            at = time.time() - age
            os.utime(path, (at, at))
            self.assertEqual(can_restart(path), expected)

    def test_supervisor_preserves_external_qgc_and_checks_restart_again(self):
        self.out.mkdir()
        (self.out / 'px.log').write_text('Simulator connected\nStartup script returned successfully')
        for owned, allowed in [(False, True), (True, False), (True, True)]:
            args = self.mock
            args.qgc = self.root / 'QGC' if owned else None
            session = Session(self.out, args)
            sim = Mock(pid=5, returncode=0)
            sim.poll.side_effect = [None, 0]
            px = Mock(pid=6)
            px.poll.return_value = None
            old, new = Mock(pid=7), Mock(pid=8)
            old.poll.return_value = None
            (self.out / 'restart-qgc').touch()
            with patch('sitl.check_stop'), patch('sitl.port_available'), patch('sitl.terminate') as terminate, \
                    patch('sitl.start', side_effect=[old, new]) as start, patch('sitl.can_restart', return_value=allowed):
                supervise(args, self.out, session, sim, px)
                expected = [old, new] if owned and allowed else [old] if owned else []
                self.assertEqual(start.call_count, len(expected))
                self.assertEqual(terminate.call_args_list, [call(p) for p in expected])
                self.assertEqual(session.data['qgc_pid'], expected[-1].pid if expected else None)
                self.assertEqual(bool(session.data.get('qgc_error')), owned and not allowed)
