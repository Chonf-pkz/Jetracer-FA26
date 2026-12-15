import json
import os
import tempfile
import threading
import unittest

from runtime.decision_log import DecisionLog


class DecisionLogTests(unittest.TestCase):
    def setUp(self):
        self._directory = tempfile.TemporaryDirectory()
        self.addCleanup(self._directory.cleanup)
        self.path = os.path.join(self._directory.name, "decisions.jsonl")

    def lines(self):
        with open(self.path, encoding="utf-8") as stream:
            return [json.loads(line) for line in stream]

    def test_each_decision_records_input_stamps_and_clocks(self):
        wall, mono = iter([1000.5, 1000.6]), iter([5.0, 5.1])
        with DecisionLog(self.path, lambda: next(wall), lambda: next(mono)) as log:
            log.log({"steering": 0.1, "throttle": 0.2}, {"scan": 999.9, "camera": 999.95})
            log.log({"state": "stop"}, {"scan": None})
        first, second = self.lines()
        self.assertEqual(first["seq"], 0)
        self.assertEqual(first["wall_s"], 1000.5)
        self.assertEqual(first["inputs"], {"camera": 999.95, "scan": 999.9})
        self.assertEqual(second["seq"], 1)
        self.assertIsNone(second["inputs"]["scan"])

    def test_lines_are_flushed_immediately(self):
        log = DecisionLog(self.path)
        self.addCleanup(log.close)
        log.log({"steering": 0.0})
        self.assertEqual(len(self.lines()), 1)

    def test_asynchronous_log_never_blocks_the_caller_and_keeps_order(self):
        log = DecisionLog(self.path, asynchronous=True)
        release, started = threading.Event(), threading.Event()
        real = log._stream

        class Slow(object):  # a disk that stalls until released
            def write(self, line):
                started.set()
                release.wait(5)
                return real.write(line)

            def flush(self):
                real.flush()

            def close(self):
                real.close()

        log._stream = Slow()
        for index in range(5):
            log.log({"n": index})  # must return at once although the first write is stuck
        self.assertTrue(started.wait(5))
        release.set()
        log.close()
        self.assertEqual([line["decision"]["n"] for line in self.lines()], [0, 1, 2, 3, 4])
        self.assertEqual([line["seq"] for line in self.lines()], [0, 1, 2, 3, 4])

    def test_asynchronous_log_reports_a_failed_writer(self):
        log = DecisionLog(self.path, asynchronous=True)

        class Broken(object):
            def write(self, line):
                raise OSError("disk full")

            def close(self):
                pass

        log._stream = Broken()
        log.log({"n": 0})
        with self.assertRaises(IOError):
            log.close()

    def test_existing_file_is_not_overwritten(self):
        with open(self.path, "w") as stream:
            stream.write("keep")
        with self.assertRaises(FileExistsError):
            DecisionLog(self.path)
        with open(self.path) as stream:
            self.assertEqual(stream.read(), "keep")

    def test_invalid_input_stamp_is_rejected(self):
        with DecisionLog(self.path) as log:
            for bad in (float("nan"), float("inf"), "1.0", True):
                with self.assertRaises(ValueError):
                    log.log({"a": 1}, {"scan": bad})
            with self.assertRaises(TypeError):
                log.log("not a dict")
        self.assertEqual(self.lines(), [])

    def test_nan_in_decision_is_rejected_not_written(self):
        with DecisionLog(self.path) as log:
            with self.assertRaises(ValueError):
                log.log({"steering": float("nan")})
        self.assertEqual(self.lines(), [])

    def test_closed_log_refuses_writes(self):
        log = DecisionLog(self.path)
        log.close()
        log.close()
        with self.assertRaises(ValueError):
            log.log({"a": 1})

    def test_concurrent_writers_keep_whole_lines_and_unique_sequence(self):
        with DecisionLog(self.path) as log:
            def work():
                for _ in range(50):
                    log.log({"x": 1}, {"scan": 1.0})
            threads = [threading.Thread(target=work) for _ in range(4)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
        self.assertEqual(sorted(line["seq"] for line in self.lines()), list(range(200)))


if __name__ == "__main__":
    unittest.main()
