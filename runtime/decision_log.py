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


def _seconds_since_fixed_point():
    """Monotonic seconds. Python 2.7 has no time.monotonic; os.times()[4] is it on Linux."""
    return os.times()[4]


class DecisionLog(object):
    def __init__(self, path, wall_clock=None, monotonic_clock=None):
        self._wall = wall_clock or time.time
        self._monotonic = monotonic_clock or getattr(time, "monotonic", _seconds_since_fixed_point)
        self._lock = threading.Lock()
        self._sequence = 0
        # O_EXCL: never overwrite an earlier log (Python 2.7 has no "x" mode).
        handle = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self._stream = io.open(handle, "w", encoding="utf-8")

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
            if self._stream is None:
                raise ValueError("log is closed")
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
            self._stream.write(line)
            self._stream.flush()
            self._sequence += 1
        return record

    def close(self):
        with self._lock:
            if self._stream is not None:
                self._stream.close()
                self._stream = None

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
