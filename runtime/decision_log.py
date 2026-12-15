"""Append-only JSON-lines log tying each driving decision to its sensor inputs.

Python 2.7 and 3.6+ (the ROS node on the car runs under 2.7). Each decision records the header stamp of every sensor
message it used, so a reader can compare those stamps with a bag recorded at
the same time (rule 8.6e (ii) and (iii)). Whether this format satisfies the
BTC is decided by their Technical Guideline, not by this module.

``wall_s`` is epoch seconds, the same time base a ROS 1 bag uses by default.
"""

import io
import json
import math
import os
import threading
import time

try:
    import queue
except ImportError:  # Python 2.7
    import Queue as queue


def _seconds_since_fixed_point():
    """Monotonic seconds. Python 2.7 has no time.monotonic; os.times()[4] is it on Linux."""
    return os.times()[4]


class DecisionLog(object):
    """``asynchronous=True`` writes on a background thread, so a slow disk never blocks the caller.

    The record (sequence number, clocks) is still fixed in log() and lines are written in order.
    The cost: if the process is killed, lines still queued are lost; close() writes them all.
    """

    def __init__(self, path, wall_clock=None, monotonic_clock=None, asynchronous=False):
        self._wall = wall_clock or time.time
        self._monotonic = monotonic_clock or getattr(time, "monotonic", _seconds_since_fixed_point)
        self._lock = threading.Lock()
        self._sequence = 0
        # O_EXCL: never overwrite an earlier log (Python 2.7 has no "x" mode).
        handle = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self._stream = io.open(handle, "w", encoding="utf-8")
        self._queue, self._writer, self._failure, self._closed = None, None, None, False
        if asynchronous:
            self._queue = queue.Queue()
            self._writer = threading.Thread(target=self._write_queued, name="decision-log-writer")
            self._writer.daemon = True
            self._writer.start()

    def _write_queued(self):
        while True:
            line = self._queue.get()
            if line is None:
                return
            try:
                self._stream.write(line)
                self._stream.flush()
            except Exception as exc:  # kept and raised in the caller's thread by log() and close()
                self._failure = exc
                return

    def log(self, decision, inputs=None):
        """Write one decision and return the record that was written.

        ``decision`` is a JSON-compatible dict (for example steering, throttle,
        state). ``inputs`` maps a sensor name to the header stamp in seconds of
        the message used, or to None when no message was available.
        """
        if not isinstance(decision, dict):
            raise TypeError("decision must be a dict")
        inputs = dict(inputs or {})
        for name, stamp in inputs.items():
            if stamp is not None and (
                    isinstance(stamp, bool) or not isinstance(stamp, (int, float))
                    or math.isinf(stamp) or math.isnan(stamp)):
                raise ValueError("input {!r} needs a finite stamp in seconds or None".format(name))
        with self._lock:
            if self._closed:
                raise ValueError("log is closed")
            if self._failure is not None:
                raise IOError("the log writer failed: {}".format(self._failure))
            record = {
                "seq": self._sequence,
                "wall_s": self._wall(),
                "monotonic_s": self._monotonic(),
                "inputs": inputs,
                "decision": decision,
            }
            line = json.dumps(record, sort_keys=True, allow_nan=False) + "\n"
            if isinstance(line, bytes):  # Python 2.7
                line = line.decode("utf-8")
            if self._queue is not None:
                self._queue.put(line)
            else:
                self._stream.write(line)
                self._stream.flush()
            self._sequence += 1
        return record

    def close(self):
        with self._lock:
            already, self._closed = self._closed, True
            if not already and self._writer is not None:
                self._queue.put(None)
        if already:
            return
        if self._writer is not None:
            self._writer.join()  # every queued line is written first
        self._stream.close()
        if self._failure is not None:
            raise IOError("the log writer failed: {}".format(self._failure))

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
