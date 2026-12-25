"""Copy the LiDAR driver to a car over one ssh login and test it there. Nothing on the car moves.

  python tools/deploy_lidar.py jetson@ADDRESS      ssh asks for the password itself
  python tools/deploy_lidar.py --out FILE          only write the script that would be sent

Goes to ~/Dekisugi/lidar-thi on the car, apart from the other programs; an earlier copy is kept as lidar-thi.cu-<time>.
"""
import argparse
import base64
import subprocess
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FILES = {name: "tools/" + name for name in ("thi.sh", "lidar_drive.py", "lidar_drive_ros.py", "lidar_raw_check.py")}
FILES.update({"runtime/" + name: "runtime/" + name for name in (
    "__init__.py", "decision_log.py", "gap_follow.py", "lidar_centering.py", "obstacle_avoidance.py",
    "smartcity_speed.py")})
FILES["smartcity_gap.json"] = "configs/smartcity_gap.json"

REMOTE = r'''
import base64, os, socket, subprocess, sys, time
root = os.path.expanduser("~/Dekisugi")
dest = os.path.join(root, "lidar-thi")
print("==CAR " + socket.gethostname())
if os.path.isdir(dest):
    kept = dest + time.strftime(".cu-%H%M%S")
    os.rename(dest, kept)
    print("Earlier copy kept: " + kept)
os.makedirs(os.path.join(dest, "runtime"))
os.makedirs(os.path.join(dest, "logs"))
for name, text in FILES.items():
    with open(os.path.join(dest, name), "wb") as stream:
        stream.write(base64.b64decode(text))
os.chmod(os.path.join(dest, "thi.sh"), 0o755)
print("COPIED {} files to {}".format(len(FILES), dest))
sys.stdout.flush()
null = open(os.devnull)
def shell(title, command):
    print("==" + title)
    sys.stdout.flush()
    code = subprocess.call(["bash", "-c", command], stdin=null, cwd=dest, stderr=subprocess.STDOUT)
    if code:
        print("   exit code {}".format(code))
        sys.stdout.flush()
    return code
bad = 0
if os.path.isfile("/opt/ros/melodic/setup.bash"):
    bad = shell("SELFTEST with this car's Python 2.7", "bash thi.sh --selftest")
    shell("ROS (read only)", """
source /opt/ros/melodic/setup.bash; export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost
if timeout 5 rosnode list; then
  echo "-- /cmd_vel"; timeout 5 rostopic info /cmd_vel; echo "-- /scan rate"; timeout 5 rostopic hz /scan 2>&1 | tail -3
else echo "ROS is not running yet: start it with thi.sh ros"; fi
true""")
else:
    print("==NO ROS MELODIC on this car: use lidar_drive.py (python3) here")
    bad = shell("SELFTEST with python3", "python3 -B lidar_drive_ros.py --selftest")
shell("DISK", "df -h --output=avail . | tail -1")
print("==" + ("SELFTEST FAILED, DO NOT DRIVE" if bad else "READY"))
'''


def build():
    parts = ["FILES = {"]
    for name, source in FILES.items():
        text = base64.b64encode((ROOT / source).read_bytes().replace(b"\r\n", b"\n")).decode()
        # Short lines: a terminal in between cuts lines of 4096 bytes.
        parts.append("%r: '''\n%s\n'''," % (name, "\n".join(textwrap.wrap(text, 100))))
    return "\n".join(parts) + "\n}\n" + REMOTE


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("car", nargs="?")
    parser.add_argument("--out")
    args = parser.parse_args()
    if bool(args.car) == bool(args.out):
        parser.error("give a car (user@address) or --out")
    if args.out:
        Path(args.out).write_text(build(), encoding="ascii", newline="\n")
        return 0
    return subprocess.run(["ssh", "-o", "ConnectTimeout=10", args.car, "python3 -B -u -"],
                          input=build().encode("ascii")).returncode


if __name__ == "__main__":
    sys.exit(main())
