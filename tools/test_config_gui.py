"""Exercise editor HTTP handlers on copies only, without a network listener."""
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import config_gui as gui


class SaveTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.file = Path(tmp) / "临时.json"
        self.handler = gui.ConfigHandler.__new__(gui.ConfigHandler)
        self.handler.config_path = self.file
        self.handler.path = "/api/config"

    def load(self):
        code, result = self.handler._config_response()
        self.assertEqual(code, 200)
        return {"config": result["config"], "revision": result["revision"]}

    def post(self, body):
        raw = json.dumps(body).encode()
        self.handler.headers = {"Content-Length": str(len(raw))}
        self.handler.rfile = io.BytesIO(raw)
        with patch.object(self.handler, "_send_json") as send:
            self.handler.do_POST()
            send.assert_called_once()
            return send.call_args.args

    def assertPreserved(self, before, after):
        if isinstance(before, dict):
            for k, v in before.items():
                self.assertIn(k, after)
                self.assertPreserved(v, after[k])
        elif isinstance(before, list):
            self.assertEqual(len(before), len(after))
            for a, b in zip(before, after):
                self.assertPreserved(a, b)
        else:
            self.assertEqual(before, after)

    def test_examples_keep_extensions_and_consecutive_edits(self):
        for path in sorted((gui.REPO_ROOT / "config").glob("*.json")):
            with self.subTest(example=path.name):
                before = json.loads(path.read_text(encoding="utf-8-sig"))
                before["extra"] = {"example": 42}
                before["vehicles"][0].setdefault("sensors", {})["calibration"] = [1, 2]
                self.file.write_text(json.dumps(before), encoding="utf-8-sig")
                body = self.load()
                code, res = self.post(body)
                self.assertEqual(code, 200, res)
                self.assertPreserved(before, json.loads(self.file.read_bytes()))
                body["revision"] = res["revision"]
                body["config"]["vehicles"][0]["name"] = "updated"
                code, res = self.post(body)
                self.assertEqual(code, 200, res)
                before["vehicles"][0]["name"] = "updated"
                self.assertPreserved(before, json.loads(self.file.read_bytes()))

    def test_conflict_and_missing_revision(self):
        new = self.load()
        self.assertEqual(self.post(new)[0], 200)
        self.assertEqual(self.post(new)[0], 409)
        body = self.load()
        self.assertEqual(self.post({"config": body["config"]})[0], 409)
        changed = self.file.read_bytes().replace(b"kestrel_quad", b"kestrel_test")
        self.file.write_bytes(changed)
        self.assertEqual(self.post(body)[0], 409)
        self.assertEqual(self.file.read_bytes(), changed)
        self.file.unlink()
        self.assertEqual(self.post(body)[0], 409)
        self.assertFalse(self.file.exists())

    def test_failure_preserves_previous_file(self):
        self.file.write_bytes(gui.DEFAULT_CONFIG_PATH.read_bytes())
        body = self.load()
        old = self.file.read_bytes()
        with patch("config_gui.os.replace", side_effect=OSError("test failure")):
            self.assertEqual(self.post(body)[0], 500)
        self.assertEqual(self.file.read_bytes(), old)
        body["config"]["vehicles"] = []
        self.assertEqual(self.post(body)[0], 422)
        self.assertEqual(self.file.read_bytes(), old)

    def test_browser_supplies_revision_and_retains_hil_options(self):
        html = gui.TEMPLATE.read_text(encoding="utf-8")
        save = html.split("async function saveConfig()", 1)[1].split("function downloadJson", 1)[0]
        self.assertIn("revision: state.revision", save)
        self.assertIn("...v.hil_tcp, bind", html)

    def test_cli_commands_start_studio_without_autostart_or_server(self):
        import os
        import kestrel
        folder = self.file.parent / "bin"
        folder.mkdir()
        binary = folder / ("kestrel-studio.exe" if os.name == "nt" else "kestrel-studio")
        binary.touch()
        with patch.object(kestrel, "ROOT", folder.parent), patch.dict(os.environ, {
                "KESTREL_STUDIO_AUTOSTART": "1", "KESTREL_STUDIO_CSV": "stale.csv"}), \
                patch("kestrel.subprocess.call", return_value=0) as launch:
            with patch("sys.argv", ["kestrel.py", "config-gui", str(self.file)]):
                self.assertEqual(kestrel.main(), 0)
            args, kwargs = launch.call_args
            self.assertEqual(args[0], [str(binary), str(self.file.resolve())])
            self.assertNotIn("KESTREL_STUDIO_CSV", kwargs["env"])
            self.assertEqual(kwargs["env"]["KESTREL_STUDIO_AUTOSTART"], "0")
            with patch("sys.argv", ["kestrel.py", "monitor", "flight.csv", "--live"]):
                self.assertEqual(kestrel.main(), 0)
            args, kwargs = launch.call_args
            self.assertEqual(args[0], [str(binary)])
            self.assertEqual(kwargs["env"]["KESTREL_STUDIO_LIVE"], "1")
            self.assertEqual(kwargs["env"]["KESTREL_STUDIO_CSV"], str(Path("flight.csv").resolve()))

    def test_legacy_entry_points_no_longer_launch_web_servers(self):
        import importlib.util
        import sys
        path = gui.REPO_ROOT / "monitor" / "monitor_gui.py"
        spec = importlib.util.spec_from_file_location("legacy_monitor", path)
        module = importlib.util.module_from_spec(spec)
        with patch.object(sys, "path", [str(path.parent), *sys.path]):
            spec.loader.exec_module(module)
        csv = "航迹.csv"
        with patch("kestrel.studio", return_value=0) as start:
            self.assertEqual(gui.main([str(self.file)]), 0)
            start.assert_called_once_with(project=str(self.file))
            self.assertEqual(module.main([csv, "--live"]), 0)
            start.assert_called_with(csv=Path(csv), live=True)
            self.assertEqual(module.main([csv]), 0)
            start.assert_called_with(csv=Path(csv), live=False)
            with patch.object(module, "build_report") as report:
                self.assertEqual(module.main([str(path), "--out", "export.html"]), 0)
                report.assert_called_once_with(path, "export.html")
            self.assertEqual(start.call_count, 3)
