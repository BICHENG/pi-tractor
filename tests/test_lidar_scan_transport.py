from concurrent.futures import ThreadPoolExecutor, TimeoutError
from http.client import HTTPConnection
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "cvpilot"), str(ROOT / "tools")]

from a733_chassis_ws import WebSocketServer
from course_trial import fetch_scan


class LidarScanTransportTest(unittest.TestCase):
    def test_control_fetch_waits_for_next_sweep_with_a_decode_clock_deadline(self):
        service = WebSocketServer("127.0.0.1", 0, Path("unused"), ROOT, ROOT / "config/chassis.ini")
        preview = service.lidar
        preview.device = Path("simulated-lidar")
        preview.thread = threading.current_thread()

        def publish(sequence):
            decoded = time.monotonic()
            frame = {"sequence": sequence, "hz": 10, "points": [(9000, 600)],
                     "course": {"fov_deg": 180}, "sweep_end_cd": 0, "sweep_direction": -1}
            with preview.changed:
                preview.sequence = sequence
                preview.latest = decoded, frame, b""
                preview.changed.notify_all()
            return decoded

        publish(12)
        client_socket, service_socket = socket.socketpair()
        with client_socket, service_socket, ThreadPoolExecutor(max_workers=2) as threads:
            client_socket.settimeout(1.0)
            service_socket.settimeout(1.0)
            connection = HTTPConnection("127.0.0.1")
            connection.sock = client_socket
            served = threads.submit(service._handle, service_socket)
            with patch("course_trial.HTTPConnection", return_value=connection):
                fetching = threads.submit(fetch_scan, after=12)
                with self.assertRaises(TimeoutError):
                    fetching.result(timeout=.025)
                decoded = publish(13)
                scan, valid_until = fetching.result(timeout=1.0)
            served.result(timeout=1.0)

        self.assertEqual((scan["sequence"], scan["course"]["fov_deg"], scan["points"]), (13, 180, [[9000, 600]]))
        self.assertAlmostEqual(valid_until, decoded + .18, places=7)


if __name__ == "__main__":
    unittest.main()
