"""Durable camera sessions on the Jetson and a dataset receiver on the PC."""

import argparse
import base64
import contextlib
import http.client
import itertools
import json
import logging
import re
import socketserver
import sqlite3
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.parse import urlsplit


BATCH_SIZE = 8
MAX_JPEG_BYTES = 2 * 1024 * 1024
MAX_METADATA_BYTES = 128 * 1024
MAX_REQUEST_BYTES = BATCH_SIZE * (2 * MAX_JPEG_BYTES + MAX_METADATA_BYTES)
UPLOAD_TIMEOUT = 3
LOGGER = logging.getLogger(__name__)


def _database(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    database = sqlite3.connect(str(path), timeout=10)
    try:
        database.execute("PRAGMA journal_mode=WAL")
        database.execute("PRAGMA synchronous=FULL")
        database.executescript("""
            CREATE TABLE IF NOT EXISTS sessions (
                session_id TEXT PRIMARY KEY, next_frame INTEGER NOT NULL
            );
            CREATE TABLE IF NOT EXISTS frames (
                session_id TEXT NOT NULL, frame_id INTEGER NOT NULL,
                metadata TEXT NOT NULL, jpeg BLOB NOT NULL,
                PRIMARY KEY (session_id, frame_id)
            );
        """)
    except Exception:
        database.close()
        raise
    return database


def _session_id(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", value):
        raise ValueError("invalid session ID")
    return value


def _metadata_json(metadata):
    if not isinstance(metadata, dict) or type(metadata.get("capture_ns")) is not int:
        raise ValueError("metadata requires integer capture_ns")
    if metadata["capture_ns"] < 0:
        raise ValueError("invalid capture_ns")
    encoded = json.dumps(metadata, sort_keys=True, separators=(",", ":"), allow_nan=False)
    if len(encoded) > MAX_METADATA_BYTES:
        raise ValueError("metadata too large")
    return encoded


def _validate_jpeg(jpeg):
    if not (isinstance(jpeg, bytes) and 4 < len(jpeg) <= MAX_JPEG_BYTES
            and jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")):
        raise ValueError("invalid JPEG or JPEG too large")


class _Upload:
    def __init__(self, endpoint):
        address = urlsplit(endpoint)
        if (address.scheme != "http" or not address.hostname or address.username
                or address.password or address.query or address.fragment
                or address.path not in ("", "/frames")):
            raise ValueError("endpoint must be http://HOST:PORT/frames")
        self.connection = http.client.HTTPConnection(
            address.hostname, address.port, timeout=UPLOAD_TIMEOUT
        )

    def close(self):
        self.connection.close()

    def send_batch(self, database):
        rows = database.execute(
            "SELECT session_id, frame_id, metadata, jpeg FROM frames ORDER BY rowid LIMIT ?",
            (BATCH_SIZE,),
        ).fetchall()
        if not rows:
            return 0
        frames = [
            [session, number, json.loads(metadata), base64.b64encode(jpeg).decode("ascii")]
            for session, number, metadata, jpeg in rows
        ]
        body = json.dumps(frames, separators=(",", ":"), allow_nan=False).encode("ascii")
        self.connection.request("POST", "/frames", body, {"Content-Type": "application/json"})
        response = self.connection.getresponse()
        acknowledgement = response.read(4096)
        expected = [[session, number] for session, number, _, _ in rows]
        if response.status != 200 or acknowledgement != _acknowledgement(expected):
            raise RuntimeError("receiver did not acknowledge batch (HTTP {})".format(response.status))
        with database:
            database.executemany(
                "DELETE FROM frames WHERE session_id=? AND frame_id=?", expected
            )
        return len(rows)


def _acknowledgement(ids):
    return json.dumps(ids, separators=(",", ":")).encode("ascii")


class SessionRecorder:
    """Commit JPEGs locally on append, then optionally upload in a background thread."""

    def __init__(self, spool_path, endpoint=None, session_id=None):
        self.spool_path = spool_path
        self.session_id = _session_id(uuid.uuid4().hex if session_id is None else session_id)
        self._upload = _Upload(endpoint) if endpoint else None
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._writer = None

    def __enter__(self):
        self._writer = _database(self.spool_path)
        if self._upload:
            self._thread = threading.Thread(target=self._send, daemon=True)
            self._thread.start()
        return self

    def __exit__(self, *_):
        self._writer.close()
        self._writer = None
        if self._thread:
            self._finish_by = time.monotonic() + UPLOAD_TIMEOUT
            self._stop.set()
            self._ready.set()
            self._thread.join(timeout=2 * UPLOAD_TIMEOUT + 1)

    def append(self, jpeg_bytes, metadata_dict):
        if self._writer is None:
            raise RuntimeError("open the recorder with a with statement")
        _validate_jpeg(jpeg_bytes)
        metadata = dict(metadata_dict)
        metadata.setdefault("capture_ns", int(time.time() * 1_000_000_000))
        encoded = _metadata_json(metadata)
        with self._writer:
            self._writer.execute("INSERT OR IGNORE INTO sessions VALUES (?, 0)", (self.session_id,))
            number, = self._writer.execute(
                "SELECT next_frame FROM sessions WHERE session_id=?", (self.session_id,)
            ).fetchone()
            self._writer.execute(
                "INSERT INTO frames VALUES (?, ?, ?, ?)", (self.session_id, number, encoded, jpeg_bytes)
            )
            self._writer.execute(
                "UPDATE sessions SET next_frame=? WHERE session_id=?", (number + 1, self.session_id)
            )
        self._ready.set()
        return number

    def _send(self):
        offline = False
        try:
            with contextlib.closing(_database(self.spool_path)) as database:
                while not self._stop.is_set() or time.monotonic() < self._finish_by:
                    try:
                        self._ready.clear()
                        count = self._upload.send_batch(database)
                    except (OSError, http.client.HTTPException, RuntimeError, sqlite3.Error) as exc:
                        self._upload.close()
                        if not offline:
                            LOGGER.warning("Upload paused. Frames remain on Jetson (%s).", exc)
                        offline = True
                        if self._stop.wait(1):
                            break
                        continue
                    if offline and count:
                        LOGGER.info("Camera upload resumed.")
                        offline = False
                    if not count:
                        if self._stop.is_set():
                            break
                        self._ready.wait(1)
        except sqlite3.Error as exc:
            LOGGER.warning("Could not open the upload spool (%s).", exc)
        finally:
            self._upload.close()


class _FrameConflict(Exception):
    pass


def _receive_batch(database, body):
    frames = json.loads(body.decode("utf-8"))
    if not isinstance(frames, list) or not 1 <= len(frames) <= BATCH_SIZE:
        raise ValueError("invalid frame batch")

    acknowledged = []
    with database:
        # Hold the writer lock while comparing retries with previously stored frames.
        database.execute("BEGIN IMMEDIATE")
        for frame in frames:
            if not isinstance(frame, list) or len(frame) != 4:
                raise ValueError("invalid frame")
            session, number, metadata, payload = frame
            _session_id(session)
            if type(number) is not int or not 0 <= number < 2 ** 63:
                raise ValueError("invalid frame ID")
            encoded = _metadata_json(metadata)
            jpeg = base64.b64decode(payload, validate=True)
            _validate_jpeg(jpeg)
            existing = database.execute(
                "SELECT metadata, jpeg FROM frames WHERE session_id=? AND frame_id=?", (session, number)
            ).fetchone()
            if existing is None:
                database.execute("INSERT INTO frames VALUES (?, ?, ?, ?)", (session, number, encoded, jpeg))
            elif existing != (encoded, jpeg):
                raise _FrameConflict("frame already exists with different data")
            acknowledged.append([session, number])
    return _acknowledgement(acknowledged)


class _Receiver(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_request(self, code="-", size="-"):
        if code != 200:
            super().log_request(code, size)

    def do_POST(self):
        if self.path != "/frames":
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if not 0 < length <= MAX_REQUEST_BYTES:
            self.send_error(400, "Invalid batch size")
            return
        try:
            body = self.rfile.read(length)
            if len(body) != length:
                raise ValueError("incomplete request body")
            with contextlib.closing(_database(self.server.database_path)) as database:
                acknowledgement = _receive_batch(database, body)
        except (ValueError, TypeError, RecursionError):
            self.send_error(400, "Invalid frame batch")
            return
        except _FrameConflict:
            self.send_error(409, "Frame ID conflict")
            return
        except sqlite3.Error:
            LOGGER.exception("Could not save camera batch")
            self.send_error(503, "Could not save camera batch")
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(acknowledgement)))
        self.end_headers()
        self.wfile.write(acknowledgement)


class Receiver(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True

    def __init__(self, address, database_path):
        self.database_path = database_path
        with contextlib.closing(_database(database_path)):
            super().__init__(address, _Receiver)

    def get_request(self):
        connection, address = super().get_request()
        connection.settimeout(15)
        return connection, address


def send_pending(spool_path, endpoint):
    """Drain all unacknowledged frames. A failed batch stays in the spool."""
    total = 0
    with contextlib.closing(_Upload(endpoint)) as upload, contextlib.closing(_database(spool_path)) as database:
        while True:
            count = upload.send_batch(database)
            if not count:
                return total
            total += count


def export_dataset(database_path, output):
    """Export frame bytes and capture metadata in a snapshot of the PC dataset."""
    output = Path(output)
    total = 0
    with contextlib.closing(_database(database_path)) as database:
        frames = database.execute("SELECT * FROM frames ORDER BY session_id, frame_id")
        for session, rows in itertools.groupby(frames, key=lambda row: row[0]):
            folder = output / session
            (folder / "images").mkdir(parents=True, exist_ok=True)
            temporary = folder / ("frames-" + uuid.uuid4().hex + ".tmp")
            try:
                with temporary.open("w", encoding="utf-8", newline="\n") as manifest:
                    for _, number, metadata, jpeg in rows:
                        name = "images/frame_{:06d}.jpg".format(number)
                        (folder / name).write_bytes(jpeg)
                        record = {"session_id": session, "frame_id": number, "image": name,
                                  "metadata": json.loads(metadata)}
                        manifest.write(json.dumps(record, ensure_ascii=False) + "\n")
                        total += 1
                temporary.replace(folder / "frames.jsonl")
            finally:
                if temporary.exists():
                    temporary.unlink()
    return total


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action")
    serve = actions.add_parser("serve", help="Receive JPEG batches on the PC")
    serve.add_argument("--database", required=True)
    serve.add_argument("--bind", default="127.0.0.1")
    serve.add_argument("--port", type=int, default=8765)
    send = actions.add_parser("send", help="Send pending Jetson frames")
    send.add_argument("--spool", required=True)
    send.add_argument("--endpoint", required=True)
    export = actions.add_parser("export", help="Export JPEGs and metadata")
    export.add_argument("--database", required=True)
    export.add_argument("--output", required=True)
    args = parser.parse_args()
    try:
        if args.action == "serve":
            with Receiver((args.bind, args.port), args.database) as receiver:
                print("Receiving frames on {}:{}".format(*receiver.server_address), flush=True)
                receiver.serve_forever()
        elif args.action == "send":
            print("Sent {} pending frames".format(send_pending(args.spool, args.endpoint)))
        elif args.action == "export":
            print("Exported {} frames".format(export_dataset(args.database, args.output)))
        else:
            parser.error("choose serve, send or export")
    except KeyboardInterrupt:
        return 130
    except (OSError, http.client.HTTPException, ValueError, RuntimeError, sqlite3.Error) as exc:
        parser.exit(1, "{}\n".format(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
