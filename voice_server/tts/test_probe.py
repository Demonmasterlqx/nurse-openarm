import json
import subprocess
import sys
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread


class KokoroStub(BaseHTTPRequestHandler):
    def do_GET(self):
        self.server.calls.append((self.command, self.path))
        self.send_response(200)
        self.end_headers()
        self.wfile.write(json.dumps({"voices": self.server.voices}).encode())

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.server.calls.append((self.command, self.path, body))
        self.send_response(200)
        self.end_headers()
        self.wfile.write(self.server.pcm)


class ProbeTest(unittest.TestCase):
    def setUp(self):
        self.server = HTTPServer(("127.0.0.1", 0), KokoroStub)
        self.addCleanup(self.server.server_close)
        thread = Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.02}
        )
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(self.server.shutdown)
        self.server.calls = []
        self.server.voices = [{"id": "zf_xiaobei"}]
        self.server.pcm = b"\x01\x00" * 24000
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name) / "probe.pcm"

    def probe(self):
        return subprocess.run(
            [
                sys.executable,
                Path(__file__).with_name("probe.py"),
                "请抬左手。",
                "--base-url",
                f"http://127.0.0.1:{self.server.server_port}/v1",
                "-o",
                self.output,
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=5,
        )

    def test_pcm(self):
        result = self.probe()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            self.server.calls,
            [
                ("GET", "/v1/audio/voices"),
                (
                    "POST",
                    "/v1/audio/speech",
                    {
                        "model": "kokoro",
                        "voice": "zf_xiaobei",
                        "input": "请抬左手。",
                        "response_format": "pcm",
                    },
                ),
            ],
        )
        self.assertEqual(self.output.read_bytes(), self.server.pcm)
        self.assertRegex(
            result.stdout, r"first_byte_ms=\S+ total_ms=\S+ duration_s=1\.000"
        )

    def test_rejected_pcm(self):
        for pcm, message in [(b"", "响应为空"), (b"x", "奇数"), (b"xx", "时长超出")]:
            with self.subTest(message=message):
                self.server.pcm = pcm
                result = self.probe()
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(message, result.stderr)
                self.assertFalse(self.output.exists())

    def test_missing_voice(self):
        self.server.voices = [{"id": "zm_yunxi"}]
        result = self.probe()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("缺少 zf_xiaobei", result.stderr)
        self.assertEqual(self.server.calls, [("GET", "/v1/audio/voices")])
