from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
import json
import os
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from a733_chassis_ws import WebSocketServer


FIXTURE = '''import json
from pathlib import Path
import sys
import time

arguments = sys.argv[1:]
mode = 'obstacle' if '--obstacles' in arguments else 'mapped'
if '--line' in arguments:
    i = arguments.index('--line') + 1
    arguments[i] = str(Path(arguments[i]).resolve())
assert arguments == {
    'mapped': ['--execute', '--benchmark', 'rolling', '--line', str(Path.cwd() / 'open-line.npz')],
    'obstacle': ['--execute', '--benchmark', 'rolling', '--line', str(Path.cwd() / 'open-line.npz'),
                 '--obstacles', '--colored-obstacles'],
}[mode]
run = Path('runs') / f'{mode}-fixture'
run.mkdir(parents=True)
status = 'lap_completed'
try:
    print(json.dumps({'event': 'benchmark', 'directory': str(run.resolve())}), flush=True)
    until = time.monotonic() + 4
    while not Path('finish').exists() and time.monotonic() < until:
        time.sleep(.01)
except KeyboardInterrupt:
    status = 'interrupted'
result = {'event': 'result', 'status': status, 'parked': True,
          'laps': 3 if status == 'lap_completed' else 0, 'recording_complete': True}
(run / 'summary.json').write_text(json.dumps(result), encoding='utf-8')
print(json.dumps(result), flush=True)
sys.exit(0 if status == 'lap_completed' else 1)
'''


class LidarLapEntryTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        script = self.root / "cvpilot/lidar_nav.py"
        script.parent.mkdir()
        script.write_text(FIXTURE, encoding="utf-8")
        self.server = WebSocketServer("127.0.0.1", 0, Path("unused"), self.root / "webui", ROOT / "config/chassis.ini")
        self.server.lidar_lap.open_line = self.root / "open-line.npz"
        self.server.lidar_lap.open_line.with_suffix(".json").touch()

    def request(self, method="GET", origin="http://board", *, mode=None, target="/lidar/run"):
        headers = {"Origin": origin}
        if mode is not None:
            headers["X-Pi-Tractor-Lidar-Mode"] = mode
        client, server = socket.socketpair()
        with client, server, ThreadPoolExecutor(max_workers=1) as pool:
            client.settimeout(2)
            server.settimeout(2)
            served = pool.submit(self.server._handle, server)
            http = HTTPConnection("board")
            http.sock = client
            http.request(method, target, headers=headers)
            response = http.getresponse()
            body = response.read()
            served.result(timeout=2)
            return response.status, json.loads(body) if response.status == 200 else None

    def wait_for(self, key, value):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            _, state = self.request()
            if state.get(key) == value:
                return state
            time.sleep(.01)
        self.fail(f"Expected {key}={value}, got {state}")

    def test_same_origin_start_is_idempotent_and_reports_the_archived_finish(self):
        self.assertEqual(self.request("POST", "https://other.example"), (403, None))
        self.assertEqual(self.request()[1]["status"], "idle")
        with ThreadPoolExecutor(max_workers=2) as callers:
            self.assertEqual([result[1]["status"] for result in callers.map(self.request, ["POST", "POST"])],
                             ["active", "active"])
        self.wait_for("run_id", "obstacle-fixture")
        (self.root / "finish").touch()
        finished = self.wait_for("status", "lap_completed")
        self.assertEqual((finished["laps"], finished["parked"], finished["recording_complete"]), (3, True, True))
        saved = json.loads((self.root / "runs/obstacle-fixture/summary.json").read_text(encoding="utf-8"))
        self.assertEqual((saved["status"], saved["laps"]), ("lap_completed", 3))

    def test_page_mode_selects_the_run_and_stays_fixed_until_it_finishes(self):
        self.assertEqual(self.request("POST", mode="unknown"), (400, None))
        self.assertEqual(self.request("GET", mode="open")[1]["status"], "idle")
        self.assertEqual(self.request("POST", mode="open")[1]["mode"], "open")
        self.assertEqual(self.request("POST", mode="obstacle")[1]["mode"], "open")
        self.wait_for("run_id", "mapped-fixture")
        (self.root / "finish").touch()
        self.wait_for("status", "lap_completed")
        self.assertEqual(self.request("POST", mode="obstacle")[1]["mode"], "obstacle")
        self.wait_for("run_id", "obstacle-fixture")
        self.wait_for("status", "lap_completed")

    def test_open_and_obstacle_buttons_share_the_configured_line(self):
        self.server.lidar_lap.open_line.touch()
        self.assertEqual(self.request("POST", mode="open")[1]["mode"], "open")
        self.wait_for("run_id", "mapped-fixture")
        (self.root / "finish").touch()
        self.wait_for("status", "lap_completed")
        self.assertEqual(self.request("POST", mode="obstacle")[1]["mode"], "obstacle")
        self.wait_for("run_id", "obstacle-fixture")
        self.wait_for("status", "lap_completed")

    def test_map_shows_the_saved_course_before_the_first_run(self):
        import numpy as np

        np.savez(self.root / "map.npz", evidence=[[-8, 8], [0, -8]], origin=[-20, -20],
                 resolution_mm=20, pose=[0, -50, 0])
        angles = np.linspace(0, 2*np.pi, 48, endpoint=False)
        np.savez(self.server.lidar_lap.open_line, s_m=.1*angles, x_m=.1*np.sin(angles),
                 y_m=-.1*np.cos(angles), yaw_rad=angles, curvature_m_inv=np.full(48, 10.0),
                 lap_length_m=.2*np.pi, parking_pose_mm=[0, -140, 0])

        with patch("a733_chassis_ws.LIDAR_MAP_FILES", (self.root / "no-run-map.json",)):
            status, payload = self.request(target="/lidar/map")

        self.assertEqual(status, 200)
        self.assertEqual(payload["grid"]["runs"], [-1, 1, 1, 1, 0, 1, -1, 1])
        self.assertEqual(payload["gate"], [0, -100, 0])
        self.assertEqual(payload["start"], [0, -140])
        self.assertEqual(payload["trace"], [])
        self.assertEqual(payload["line"][0], payload["line"][-1])

    @unittest.skipUnless(os.name == "posix", "The board uses POSIX signals")
    def test_stop_signals_the_running_child_and_waits_for_its_result(self):
        self.request("POST")
        self.wait_for("run_id", "obstacle-fixture")
        self.assertIn(self.request("DELETE")[1]["status"], ("stopping", "interrupted"))
        self.request("DELETE")
        stopped = self.wait_for("status", "interrupted")
        self.assertEqual((stopped["parked"], stopped["returncode"]), (True, 1))


if __name__ == "__main__":
    unittest.main()
