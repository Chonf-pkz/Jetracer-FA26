"""Ask the RPLIDAR on /dev/ttyACM1 for its identity directly, without ROS.

Run on the Jetson while rplidarNode is NOT running. Talks only to the LiDAR port, never to the
motor port (/dev/ttyACM0). Takes about 25 s. Standard library only (Python 3.6).
With --watch it asks repeatedly for 90 s, so the LiDAR switch and cable can be tried meanwhile, and stops
at the first valid answer.
With --scan it skips the identity question and asks for measurements at once (stop, reset, SCAN).
"""
import array
import fcntl
import os
import select
import struct
import subprocess
import sys
import termios
import time

PORT = "/dev/ttyACM1"
TCGETS2, TCSETS2 = 0x802C542A, 0x402C542B
CBAUD, BOTHER = 0o010017, 0o010000
TERMIOS2 = "=4I20B2I"


def set_raw(fd, baud):
    buf = array.array("B", bytes(struct.calcsize(TERMIOS2)))
    fcntl.ioctl(fd, TCGETS2, buf, True)
    fields = list(struct.unpack(TERMIOS2, buf.tobytes()))
    fields[0] = fields[1] = fields[3] = 0
    fields[2] = (fields[2] & ~(CBAUD | termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
                 | BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL)
    fields[-2] = fields[-1] = baud
    fcntl.ioctl(fd, TCSETS2, struct.pack(TERMIOS2, *fields))


def set_dtr(fd, on):
    fcntl.ioctl(fd, termios.TIOCMBIS if on else termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR))


def read_for(fd, seconds):
    data, end = b"", time.time() + seconds
    while time.time() < end:
        if select.select([fd], [], [], 0.05)[0]:
            data += os.read(fd, 4096)
    return data


def watch(seconds=90):
    began, inode, attempt = time.time(), None, 0
    print("WATCH: toggle the LiDAR switch and wiggle the cable now")
    while time.time() - began < seconds:
        stamp = "{:3.0f}s ".format(time.time() - began)
        dtr = attempt // 5 % 2 == 1
        attempt += 1
        try:
            current = os.stat(PORT).st_ino
            if inode is not None and current != inode:
                print(stamp + "USB_RECONNECTED")
            inode = current
            fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                set_raw(fd, 115200)
                set_dtr(fd, dtr)
                passive = read_for(fd, 0.6)
                os.write(fd, b"\xa5\x50")
                info = read_for(fd, 0.8)
            finally:
                os.close(fd)
        except (OSError, termios.error) as exc:
            print(stamp + "PORT_MISSING ({})".format(exc))
            time.sleep(0.5)
        else:
            print("{}dtr={} passive={}B info={}B {}".format(
                stamp, int(dtr), len(passive), len(info), (passive + info)[:24].hex()))
            if b"\xa5\x5a\x14" in info:
                print("RESULT: LIDAR_ANSWERS")
                return
        sys.stdout.flush()
    print("RESULT: NO_VALID_ANSWER")


def count_points(data):
    """Longest run of valid 5-byte scan samples: (samples, complete turns, samples with a distance)."""
    best = (0, 0, 0)
    for offset in range(5):
        run = turns = hits = 0
        for i in range(offset, len(data) - 4, 5):
            a, b = data[i], data[i + 1]
            if (a & 1) != (a >> 1 & 1) and b & 1:
                run, turns = run + 1, turns + (a & 1)
                hits += (data[i + 3] | data[i + 4]) > 0
                best = max(best, (run, turns, hits))
            else:
                run = turns = hits = 0
    return best


def scan():
    ok = False
    for dtr in (False, True):
        for name, command in (("SCAN", b"\xa5\x20"), ("FORCE_SCAN", b"\xa5\x21")):
            fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                set_raw(fd, 115200)
                set_dtr(fd, dtr)
                read_for(fd, 1.0)
                os.write(fd, b"\xa5\x25")
                read_for(fd, 0.2)
                os.write(fd, b"\xa5\x40")
                boot = read_for(fd, 2.0)
                os.write(fd, command)
                data = read_for(fd, 4.0)
                os.write(fd, b"\xa5\x25")
            finally:
                os.close(fd)
            samples, turns, hits = count_points(data)
            ok = ok or samples > 200
            print("dtr={} {} boot={}B data={}B header={} samples={} turns={} with_distance={} first={}".format(
                int(dtr), name, len(boot), len(data), b"\xa5\x5a\x05" in data, samples, turns, hits,
                data[:16].hex()))
            sys.stdout.flush()
    print("RESULT: " + ("SCAN_WORKS" if ok else "SCAN_NO_DATA"))


def main():
    if subprocess.call(["pgrep", "-a", "rplidarNode"]) == 0:
        sys.exit("STOP: rplidarNode is running")
    if "--watch" in sys.argv[1:]:
        return watch()
    if "--scan" in sys.argv[1:]:
        return scan()
    total, valid = 0, False
    for baud in (115200, 256000):
        for dtr in (False, True):
            fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                set_raw(fd, baud)
                set_dtr(fd, dtr)
                passive = read_for(fd, 1.5)
                os.write(fd, b"\xa5\x25")  # stop scanning
                read_for(fd, 0.3)
                os.write(fd, b"\xa5\x50")  # get device info
                info = read_for(fd, 1.0)
                os.write(fd, b"\xa5\x52")  # get health
                health = read_for(fd, 1.0)
                os.write(fd, b"\xa5\x40")  # reset the LiDAR core; an A1 prints a boot text
                boot = read_for(fd, 2.0)
            finally:
                os.close(fd)
            total += len(passive) + len(info) + len(health) + len(boot)
            ok = b"\xa5\x5a\x14" in info
            valid = valid or ok
            print("baud={} dtr={} passive={}B info={}B{} health={}B boot={}B".format(
                baud, int(dtr), len(passive), len(info), " VALID" if ok else "", len(health), len(boot)))
            for name, data in (("passive", passive), ("info", info), ("health", health), ("boot", boot)):
                if data:
                    print("   {}: {}".format(name, data[:32].hex()))
            sys.stdout.flush()
    print("RESULT: " + ("LIDAR_ANSWERS" if valid else "GARBLED_BYTES" if total else "NO_BYTES_AT_ALL"))


if __name__ == "__main__":
    main()
