import base64
import contextlib
import http.client
import json
import socket
import sqlite3
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from src.camera_record import Receiver, SessionRecorder, export_dataset, send_pending


JPEG = b"\xff\xd8camera payload\xff\xd9"
OTHER_JPEG = b"\xff\xd8another payload\xff\xd9"


class CameraRecordTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.spool = self.directory / "spool.db"
        self.destination = self.directory / "dataset.db"

    @contextlib.contextmanager
    def receiver(self, port=0):
        with Receiver(("127.0.0.1", port), self.destination) as receiver:
            thread = threading.Thread(target=receiver.serve_forever, kwargs={"poll_interval": 0.01})
            thread.start()
            try:
                yield receiver.server_address[1]
            finally:
                receiver.shutdown()
                thread.join()

    def count_frames(self, database):
        with contextlib.closing(sqlite3.connect(str(database))) as connection:
            return connection.execute("SELECT COUNT(*) FROM frames").fetchone()[0]

    def upload_raw(self, port, rows):
        frames = [
            [session, number, {"capture_ns": timestamp}, base64.b64encode(jpeg).decode("ascii")]
            for session, number, timestamp, jpeg in rows
        ]
        with contextlib.closing(http.client.HTTPConnection("127.0.0.1", port, timeout=3)) as client:
            client.request("POST", "/frames", json.dumps(frames))
            response = client.getresponse()
            response.read()
            return response.status

    def test_offline_capture_and_restart_export_bytes_and_timestamp(self):
        with SessionRecorder(self.spool, session_id="car-3") as recorder:
            self.assertEqual(recorder.append(JPEG, {"capture_ns": 1234}), 0)
        self.assertEqual(self.count_frames(self.spool), 1)

        with self.receiver() as port:
            endpoint = "http://127.0.0.1:{}/frames".format(port)
            self.assertEqual(send_pending(self.spool, endpoint), 1)
            self.assertEqual(send_pending(self.spool, endpoint), 0)
            with SessionRecorder(self.spool, endpoint, "car-3") as recorder:
                self.assertEqual(recorder.append(OTHER_JPEG, {"capture_ns": 5678}), 1)

        output = self.directory / "export"
        self.assertEqual(export_dataset(self.destination, output), 2)
        session = output / "car-3"
        rows = [json.loads(line) for line in (session / "frames.jsonl").read_text().splitlines()]
        self.assertEqual([row["metadata"]["capture_ns"] for row in rows], [1234, 5678])
        self.assertEqual([(session / row["image"]).read_bytes() for row in rows], [JPEG, OTHER_JPEG])
        self.assertEqual(self.count_frames(self.spool), 0)

    def test_lost_acknowledgement_retry_is_idempotent(self):
        row = ("session", 0, 1234, JPEG)
        with self.receiver() as port:
            self.assertEqual(self.upload_raw(port, [row]), 200)
            with SessionRecorder(self.spool, session_id="session") as recorder:
                recorder.append(JPEG, {"capture_ns": 1234})
            endpoint = "http://127.0.0.1:{}/frames".format(port)
            self.assertEqual(send_pending(self.spool, endpoint), 1)
        self.assertEqual(self.count_frames(self.destination), 1)
        self.assertEqual(self.count_frames(self.spool), 0)

    def test_recorder_uploads_queued_frames_after_receiver_returns(self):
        outage = threading.Event()
        resumed = threading.Event()
        with patch("src.camera_record.LOGGER.warning", side_effect=lambda *_: outage.set()), \
                patch("src.camera_record.LOGGER.info", side_effect=lambda *_: resumed.set()), \
                contextlib.closing(socket.socket()) as held_port:
            held_port.bind(("127.0.0.1", 0))
            port = held_port.getsockname()[1]
            with SessionRecorder(self.spool, "http://127.0.0.1:{}/frames".format(port)) as recorder:
                recorder.append(JPEG, {"capture_ns": 1234})
                self.assertTrue(outage.wait(5))
                recorder.append(OTHER_JPEG, {"capture_ns": 5678})
                self.assertEqual(self.count_frames(self.spool), 2)
                held_port.close()
                with self.receiver(port):
                    self.assertTrue(resumed.wait(5))
                    self.assertEqual(self.count_frames(self.spool), 0)
                    self.assertEqual(self.count_frames(self.destination), 2)

    def test_conflicting_retry_retains_local_frame_and_rolls_back_batch(self):
        with self.receiver() as port:
            self.assertEqual(self.upload_raw(port, [("session", 1, 44, JPEG)]), 200)
            with SessionRecorder(self.spool, session_id="session") as recorder:
                recorder.append(JPEG, {"capture_ns": 43})
                recorder.append(OTHER_JPEG, {"capture_ns": 44})
            with self.assertRaisesRegex(RuntimeError, "HTTP 409"):
                send_pending(self.spool, "http://127.0.0.1:{}/frames".format(port))
        self.assertEqual(self.count_frames(self.destination), 1)
        self.assertEqual(self.count_frames(self.spool), 2)


if __name__ == "__main__":
    unittest.main()
