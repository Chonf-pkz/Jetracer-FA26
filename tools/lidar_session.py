"""Start Smartcity ROS processes from the Jetson's Python 3.6 Jupyter kernel."""

import json
import os
import signal
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from urllib.request import urlopen

from runtime.smartcity_race import setup_race
from runtime.smartcity_speed import MAX_TRIAL_SPEED_MPS, MAX_UNCALIBRATED_SPEED_MPS, validate_trial_speeds


SCAN_TOPIC = "/scan"
IMAGE_TOPIC = "/csi_cam_0/image_raw"
MAX_NOTEBOOK_SPEED_MPS = MAX_TRIAL_SPEED_MPS
# LiDAR centre to the car's tail, measured 2026-12-17 with tools/measure_clearance.py (tail against a wall,
# 0.157 m, one reading, next to the LiDAR's 0.15 m minimum range).
MEASURED_CAR_REAR_M = 0.157
STACK_NODES = {"/rplidarNode", "/jetracer", "/csi_cam_0", "/slam_gmapping",
               "/odom_ekf_node", "/robot_pose_ekf", "/base_footprint_to_imu",
               "/base_footprint_to_laser"}
ROS_SHELL = (
    'source /opt/ros/melodic/setup.bash && source "$1" && shift && '
    'unset ROS_IP && export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311 && exec "$@"'
)


class LidarSession:
    def __init__(self, root, workspace):
        self.root = Path(root).resolve()
        self.setup = Path(workspace).expanduser() / "devel" / "setup.bash"
        # On the Jetson the F2 files are copied flat into smartcity-f2/.
        # A leftover tools/ directory from an older checkout must not shadow them.
        self.node = self.root / "decision_node.py"
        if not self.node.is_file():
            self.node = self.root / "tools" / "decision_node.py"
        for path in (self.setup, self.node):
            if not path.is_file():
                raise RuntimeError("Thiếu file {}".format(path))
        self.slam = None
        self.decision = None
        self.decision_drives = False
        self.decision_stopped = False
        self.dashboard = None
        self.logs = {}

    def _command(self, argv):
        return ["bash", "-c", ROS_SHELL, "smartcity-f1", str(self.setup)] + argv

    def _query(self, argv):
        return subprocess.check_output(self._command(argv), cwd=str(self.root),
                                       stderr=subprocess.STDOUT, universal_newlines=True, timeout=5)

    def _nodes(self):
        try:
            return set(self._query(["rosnode", "list"]).split())
        except subprocess.CalledProcessError as exc:
            if "Unable to communicate with master" in exc.output:
                return set()
            raise

    @staticmethod
    def _running(process):
        return process is not None and process.poll() is None

    def _start(self, name, argv):
        log_dir = self.root / "logs"
        log_dir.mkdir(exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        path = log_dir / "notebook_{}_{}.log".format(name, stamp)
        with path.open("xb") as output:
            if name == "decision":  # which file and flags were really started (the car can hold several copies)
                output.write("Launch: {}\n".format(" ".join(argv)).encode("utf-8"))
                output.flush()
            process = subprocess.Popen(self._command(argv), cwd=str(self.root),
                                       stdin=subprocess.DEVNULL, stdout=output,
                                       stderr=subprocess.STDOUT, start_new_session=True,
                                       env=dict(os.environ, PYTHONUNBUFFERED="1"))
        self.logs[name] = path
        return process

    def start_ros(self):
        if self._running(self.slam):
            return "started"
        if self._running(self.decision):
            return "existing"
        nodes = self._nodes()
        if {"/rplidarNode", "/jetracer"} <= nodes:
            return "existing"
        occupied = sorted(nodes & STACK_NODES)
        if occupied:
            raise RuntimeError("Đang có phiên ROS chạy một phần: {}. Dừng launch cũ trước.".format(
                ", ".join(occupied)))
        self.slam = self._start("slam", ["roslaunch", "jetracer", "slam.launch"])
        return "started"

    def _has_message(self, topic):
        try:
            return bool(self._query(["rostopic", "echo", "-n", "1", topic + "/header"]).strip())
        except (subprocess.TimeoutExpired, subprocess.CalledProcessError):
            return False

    def start_dashboard(self):
        url = "http://127.0.0.1:8765"
        if self._running(self.dashboard):
            return url
        try:
            with urlopen(url + "/health", timeout=1) as result:
                if json.load(result).get("service") == "smartcity-f2":
                    return url
        except (OSError, ValueError):
            pass
        if not self._nodes():
            raise RuntimeError("Bấm Khởi động ROS trước khi mở bảng bản đồ.")
        script = self.node.with_name("f2_dashboard.py")
        if not script.is_file():
            raise RuntimeError("Thiếu {}".format(script))
        self.dashboard = self._start("map", ["/usr/bin/python", str(script)])
        return url

    def _gap_config(self):
        # Next to the node (the car keeps it flat in smartcity-f2/), in the repo layout, or in the folder above tools/.
        candidates = [self.node.with_name("smartcity_gap.json"), self.root / "smartcity_gap.json",
                      self.root / "configs" / "smartcity_gap.json"]
        for path in candidates:
            if path.is_file():
                with path.open(encoding="utf-8") as stream:
                    return json.load(stream)
        raise RuntimeError("Không thấy smartcity_gap.json. Đã tìm: {}".format(", ".join(str(p) for p in candidates)))

    def gap_speeds(self):
        config = self._gap_config()
        return config["cruise_speed"], config["slow_speed"]

    def decision_status(self):
        if self.decision is None:
            return "Đã dừng lượt chạy." if self.decision_stopped else "Chưa bắt đầu lượt chạy."
        exit_code = self.decision.poll()
        if exit_code is None:
            mode = "Tự lái đang chạy." if self.decision_drives else "Quan sát đang chạy. Xe đứng yên."
        else:
            mode = "Lượt đã kết thúc." if exit_code == 0 else "Lượt bị từ chối hoặc kết thúc với lỗi."
        path = self.logs.get("decision")
        if path and path.is_file():
            with path.open("rb") as stream:
                stream.seek(max(0, path.stat().st_size - 4096))
                lines = stream.read(4096).decode("utf-8", errors="replace").splitlines()
            line = next((entry for entry in reversed(lines) if entry and
                         not entry.startswith("Stopped. Log:")), "")
            if line:
                for reason, message in (
                    ("route_start_mismatch", "Xe ở xa điểm đầu. Về vị trí xuất phát hoặc vẽ tuyến mới từ vị trí xe."),
                    ("route_complete", "Xe đã đến đích."),
                    ("lap_complete", "Xe đã quay lại điểm xuất phát và hoàn thành vòng."),
                    ("route_off_track", "Xe lệch khỏi tuyến. Kiểm tra vị trí và tuyến trên bản đồ."),
                    ("route_pose_jump", "Vị trí xe trên bản đồ thay đổi đột ngột."),
                    ("route_pose_unavailable", "Chưa có vị trí xe từ SLAM."),
                    ("route_corner", "Đang giảm ga và vào cua sang đoạn kế tiếp."),
                    ("route_behind_car", "Hướng tới điểm kế tiếp quá gắt so với hướng đầu xe."),
                    ("route_direction_avoid", "Đang chọn lối thoáng để né theo hướng tuyến."),
                    ("route_direction_turn", "Đang giảm ga để đổi hướng sang đoạn kế tiếp."),
                    ("route_blocked", "LiDAR chưa thấy lối thoáng để tiếp tục theo hướng tuyến."),
                    ("route_detour", "Đang né vật cản trong hành lang tuyến."),
                    ("route_rejoin", "Đang quay lại tuyến đã vẽ."),
                    ("braking_clearance", "Khoảng trống chưa đủ theo số đo phanh."),
                ):
                    if reason in line:
                        mode += "\n" + message
                        break
                mode += "\n" + line
        return mode

    def status(self):
        if self._running(self.decision):
            return self.decision_status()
        if not self._nodes():
            return "Chưa thấy ROS master. Xem log khởi động hoặc bấm Khởi động ROS."
        messages = []
        for name, topic in (("LiDAR", SCAN_TOPIC), ("Camera", IMAGE_TOPIC)):
            messages.append("{} {} {}".format(name, "có dữ liệu" if self._has_message(topic)
                                              else "chưa có dữ liệu", topic))
        return "\n".join(messages)

    def _race_setup(self, phase, attempt, direction=None):
        log_dir = self.root / "logs"
        path = log_dir / "race_course.json"
        if not path.is_file():
            raise RuntimeError("Thiếu sơ đồ chiều đường {}".format(path))
        _, metadata = setup_race(str(path), str(log_dir), phase, attempt, direction)
        return path, metadata

    def race_preview(self, phase, attempt, direction=None):
        _, metadata = self._race_setup(phase, attempt, direction)
        label = "xuôi" if metadata["direction"] == "forward" else "ngược"
        return "Lượt {} chạy chiều {}. Đặt đầu xe theo chiều này ở vạch xuất phát.".format(attempt, label)

    def start_decision(self, drive=False, duration=8, speeds=None, adaptive_speed=False,
                       route=False, saved_route=False, recover=False, auto_route=False, race=None):
        if not isinstance(duration, int) or not 1 <= duration <= 300:
            raise ValueError("Thời lượng phải là số nguyên từ 1 đến 300 giây.")
        if auto_route and (route or saved_route):
            raise ValueError("Chỉ chọn một chế độ tuyến: tự lập từ LiDAR hoặc tuyến đã vẽ.")
        if race and (route or saved_route or recover or auto_route):
            raise ValueError("Chế độ thi dùng sơ đồ và cơ chế lùi riêng.")
        race_setup = self._race_setup(*race) if race else None
        braking_path = None
        config = None
        if speeds is not None:
            cruise, slow = speeds
            if cruise > MAX_UNCALIBRATED_SPEED_MPS:
                if not adaptive_speed:
                    raise ValueError("Bật Ga thích ứng để chọn tốc độ trên 0,30 m/s.")
                braking_path = self.root / "smartcity_braking.json"
                if not braking_path.is_file():
                    braking_path = None
            try:
                config = self._gap_config() if braking_path is not None else None
                validate_trial_speeds(cruise, slow, adaptive_speed, braking_path,
                                      config["look_ahead_m"] if config is not None else None)
            except ValueError as exc:
                raise ValueError("Kiểm tra tốc độ và dữ liệu phanh: {}".format(exc)) from exc
        if self._running(self.decision):
            if self.decision_drives:
                raise RuntimeError("Tự lái đang chạy. Dùng Dừng node để kết thúc lượt.")
            if not drive:
                raise RuntimeError("Quan sát đang chạy. Xe đứng yên.")
            self.stop_decision()
        nodes = self._nodes()
        if "/smartcity_decision" in nodes:
            raise RuntimeError("Đang có node /smartcity_decision. Dừng phiên cũ trước.")
        if not self._has_message(SCAN_TOPIC):
            raise RuntimeError("Chưa nhận được /scan. Kiểm tra công tắc LiDAR và ROS.")
        argv = ["/usr/bin/python", str(self.node), "--gap", "--duration", str(duration)]
        if auto_route:
            argv.extend(["--center", "--auto-route", "--default-turn", "straight", "--return-to-start"])
        if race_setup:
            path, metadata = race_setup
            argv.extend(["--race-course", str(path), "--race-phase", metadata["phase"],
                         "--race-attempt", str(metadata["attempt"]), "--race-direction", metadata["direction"],
                         "--car-rear-m", str(MEASURED_CAR_REAR_M)])
        if adaptive_speed:
            argv.append("--adaptive-speed")
        if braking_path is not None:
            argv.extend(["--braking-profile", str(braking_path)])
        if recover:
            argv.extend(["--recover", "--car-rear-m", str(MEASURED_CAR_REAR_M)])
        if saved_route:
            saved_map = self.root / "logs" / "f2_saved_map.json"
            registration = self.root / "logs" / "f2_registration.json"
            if not saved_map.is_file() or not registration.is_file():
                raise RuntimeError("Lưu bản đồ và chọn mốc định vị lại trên bảng F2 trước.")
            argv.extend(["--saved-map", str(saved_map), "--registration", str(registration), "--route-direction"])
        elif route:
            path = self.root / "logs" / "f2_route.json"
            if not path.is_file():
                raise RuntimeError("Chưa có tuyến đã lưu trong bảng bản đồ F2.")
            argv.extend(["--route-file", str(path), "--route-direction"])
        if drive:
            if "/jetracer" not in nodes:
                raise RuntimeError("Chưa có node motor /jetracer.")
            info = self._query(["rostopic", "info", "/cmd_vel"])
            if "Publishers: None" not in info:
                raise RuntimeError("Đang có publisher /cmd_vel. Dừng bộ điều khiển cũ trước.")
            argv.append("--drive")
        if speeds is not None:
            if config is None:
                config = self._gap_config()
            config.update(cruise_speed=cruise, slow_speed=slow)
            if "creep_speed" in config:  # never above the slow speed chosen in the notebook
                config["creep_speed"] = min(config["creep_speed"], slow)
            log_dir = self.root / "logs"
            log_dir.mkdir(exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            config_path = log_dir / "notebook_gap_{}.json".format(stamp)
            with config_path.open("x", encoding="utf-8") as stream:
                json.dump(config, stream, indent=2, allow_nan=False)
                stream.write("\n")
            argv.extend(["--config", str(config_path)])
        self.decision = self._start("decision", argv)
        self.decision_drives = drive
        self.decision_stopped = False
        if speeds is not None:
            self.logs["config"] = config_path
        else:
            self.logs.pop("config", None)
        return self.logs.get("decision")

    @staticmethod
    def _stop(process):
        if not LidarSession._running(process):
            return
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                os.killpg(process.pid, sig)
                process.wait(timeout=4)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue
        raise RuntimeError("Tiến trình {} chưa thoát sau SIGINT và SIGTERM.".format(process.pid))

    def stop_decision(self):
        self.decision_stopped = self.decision is not None or self.decision_stopped
        self._stop(self.decision)
        self.decision = None
        self.decision_drives = False

    def close(self):
        self.stop_decision()
        self._stop(self.dashboard)
        self.dashboard = None
        self._stop(self.slam)
        self.slam = None
