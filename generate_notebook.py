"""Generate the Speedtrack collection, inference, benchmark and comparison notebook."""

from pathlib import Path

import json


OUTPUT_PATH = Path(__file__).resolve().parent / "live_inference.ipynb"


INTRO = r'''# JetRacer Live Control Center

Notebook hợp nhất điều khiển tay cầm, tự lái, camera và recorder.

Đặt `COLLECTION_ONLY = True` nếu chỉ muốn ghi dataset bằng tay cầm.
Chạy đầy đủ các mục setup **1–3** để khởi tạo phần cứng và thư mục lưu dữ liệu.
Mục **4** hiển thị dashboard tương tác; mục **5** cuối notebook so sánh kết quả.
Chọn **MobileNetV3-Small** trong tab Auto rồi bấm **Nạp model**. Mọi lần nạp đều đưa xe về STOP.
Kiểm tra **LIVE_JET5_SIGNS_10** và **Hỗ trợ bám làn xe 5** trước khi chạy.
Trong STOP, chọn **Đi theo biển** để thử nhận mũi tên trên từng ảnh camera 640×360.
Ga tự động khi bật tùy chọn này bị giới hạn ở 0.12. Lần đầu thử với bánh xe kê cao.
Biển đi thẳng, trái, phải điều chỉnh lái. Xe dừng khi xác nhận biển cấm đi vào ngay trước mặt
hoặc không đo được chuyển động lúc cua. Đèn giao thông vẫn chỉ hiển thị qua YOLO.
V10 đối chiếu vạch vàng với lề đỏ trắng để chỉnh về làn phải (**yellow_drift**).
Khi lề đỏ nằm bên trái, **left_border_drift** giúp giữ khoảng cách với vạch vàng.
**right_bend** hỗ trợ ôm cua phải khi đủ khoảng trống sau đảo.
**island_front** giúp tránh mép trước của đảo bên phải khi xe đi qua khoảng trống giữa hai đảo.
**wide_right** giữ lái thẳng thêm 0,6 giây so với V9 trước khi rẽ phải ở góc rộng.
**zebra** chờ qua vạch đi bộ trước khi xác nhận góc rẽ trái.
Nếu xe đang bám làn mà hai nét vàng liên tiếp đều nằm hẳn bên phải
trong 4 ảnh, xe về STOP (**opposite_lane**). Đặt xe lại giữa làn phải.
**align** tiếp tục theo dõi biển. Khi rẽ trái trên đường hai chiều, nếu góc đảo
ra ngoài ảnh, xe có thể căn theo biển và hai mép làn (**perimeter**). Khi có chữ
**WAIT SIGN**, xe chờ thấy biển lớn dần và dịch sang phải. Nếu mất dấu, xe về STOP.
**advance** giữ lái thẳng một đoạn ngắn để bánh trong đi qua góc đảo rồi **turn** mới rẽ.
Xe có thể về STOP nếu mất góc đảo, góc đảo chắn đường hoặc chân biển nằm ngay trước xe.
Để lấy lại tầm nhìn, chờ xe dừng hẳn, kiểm tra trực tiếp phía sau, tích xác nhận rồi bấm
**Lùi 1 nhịp** trong 3 giây. Chỉ dùng khi đã thử chiều quay trên xe kê cao và đoạn sau trống.
Xe lùi thẳng với lệnh ga −0.10 trong khoảng 0.45 giây rồi về STOP. Quãng lùi thực tế chưa đo.
Kiểm tra lại vị trí và ảnh trước khi bấm AUTO. Không dùng nếu xe đã mắc vào chân biển.
Khi xác nhận vùng đỏ hoặc đảo gạch chéo
trong 4 khung liên tiếp, xe về STOP. Đặt xe lại trong làn rồi mới bấm AUTO.
Khi bật **Tự ghi khi AUTO**, video và CSV theo lựa chọn ở tab Record được lưu trong records/run_*.
Bỏ chọn để so sánh với điều khiển cũ. Chọn ga tối thiểu thấp hơn ga tối đa để xe giảm ga khi vào cua.
Bật **YOLO nền** để xem ảnh nhận diện riêng và ghi log vào `records/signals/`.
YOLO chỉ hiển thị và ghi log, kể cả khi xe đang AUTO.
Tab **Benchmark** ghi một lượt chạy cho model hiện tại: bắt đầu ở vạch xuất phát,
đánh dấu vòng/chạm vạch/can thiệp bằng nút. Chỉ bật xác nhận quan sát khi có người
ghi đầy đủ các sự kiện; thiếu quan sát sẽ được hiển thị là chưa biết, không phải 0.
**Cell cuối** đọc kết quả đã lưu để chọn và so sánh 1–3 lượt chạy, chạy lại tùy ý.

Quy tắc an toàn:

- Xe luôn khởi động ở chế độ **STOP**.
- Dataset huấn luyện chỉ được ghi trong chế độ **MANUAL** từ frame camera raw.
- Chế độ **AUTO** có thể ghi video overlay và telemetry để đánh giá, nhưng
  không dùng lệnh tự sinh làm nhãn huấn luyện.
- Chuyển chế độ sẽ tự dừng phiên record hiện tại để không trộn nguồn nhãn.
'''


SETUP = r'''# ============================================================
# 1. SETUP IMPORTS, PROJECT PATHS, AND CLEAN OLD CALLBACKS
# ============================================================
import os
import html

COLLECTION_ONLY = None  # Tự nhận model xe 5. Đặt COLLECTION_ONLY = True để chỉ thu dataset.
LIVE_BUILD = "LIVE_JET5_SIGNS_10"

# JetPack 4/OpenBLAS trên Nano có thể chọn nhầm CPU kernel.
os.environ.setdefault("OPENBLAS_CORETYPE", "ARMV8")

import sys
import csv
import cv2
import glob
import queue
import time
import threading
import traceback
import numpy as np
import traitlets
import ipywidgets.widgets as widgets

from pathlib import Path
from datetime import datetime
from IPython.display import display


# Giữ lại xe để không tạo thêm một đối tượng ServoKit không cần thiết.
_previous_car = globals().get("car")
_previous_camera = globals().get("camera")

# Nếu cell output đã chạy trước đó, dừng dashboard đúng cách.
_old_shutdown = globals().get("shutdown_dashboard")
if callable(_old_shutdown):
    try:
        _old_shutdown(release_camera=True)
    except Exception:
        pass

# Tương thích với các bản notebook cũ chưa có shutdown_dashboard.
_old_record_event = globals().get("_record_stop_event")
if _old_record_event is not None:
    try:
        _old_record_event.set()
    except Exception:
        pass

for _old_link_name in ("steering_link", "throttle_link"):
    _old_link = globals().get(_old_link_name)
    if _old_link is not None:
        try:
            _old_link.unlink()
        except Exception:
            pass

if _previous_car is not None:
    try:
        _previous_car.throttle = 0.0
        _previous_car.steering = 0.0
    except Exception:
        pass

if _previous_camera is not None:
    for _callback_name in (
        "_on_camera_frame",
        "_update_camera_preview",
        "update_camera",
    ):
        _old_callback = globals().get(_callback_name)
        if _old_callback is not None:
            try:
                _previous_camera.unobserve(_old_callback, names="value")
            except Exception:
                pass
    try:
        _previous_camera.running = False
    except Exception:
        pass
    try:
        _previous_camera.cap.release()
    except Exception:
        pass
    time.sleep(2.0)


PROJECT_ROOT = Path.cwd()
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

# ------------------------------------------------------------
# Khôi phục package JetRacer trên các image JetPack cũ.
# ------------------------------------------------------------
try:
    from jetracer.nvidia_racecar import NvidiaRacecar
except ModuleNotFoundError as original_error:
    candidate_files = [
        Path("/home/jetson/jetracer/jetracer/nvidia_racecar.py"),
        Path("/home/jetson/ws/jetracer/jetracer/nvidia_racecar.py"),
        Path(
            "/usr/local/lib/python3.6/dist-packages/"
            "jetracer/nvidia_racecar.py"
        ),
        Path(
            "/usr/lib/python3/dist-packages/"
            "jetracer/nvidia_racecar.py"
        ),
        Path(
            "/home/jetson/.local/lib/python3.6/"
            "site-packages/jetracer/nvidia_racecar.py"
        ),
    ]
    candidate_files += [
        Path(path)
        for path in glob.glob(
            "/usr/local/lib/python3.6/dist-packages/"
            "jetracer*.egg/jetracer/nvidia_racecar.py"
        )
    ]
    jetracer_file = next(
        (path for path in candidate_files if path.exists()),
        None,
    )
    if jetracer_file is None:
        try:
            from runtime.jetracer_fallback import NvidiaRacecar
            print("⚠️ Dùng driver JetRacer dự phòng trong runtime/")
        except (ModuleNotFoundError, ImportError) as fallback_error:
            raise ModuleNotFoundError(
                "Thiếu driver xe. Hãy upload runtime/jetracer_fallback.py và "
                "cài adafruit-circuitpython-servokit. Chi tiết: {}"
                .format(fallback_error)
            ) from original_error
    else:
        jetracer_root = str(jetracer_file.parent.parent)
        if jetracer_root not in sys.path:
            sys.path.insert(0, jetracer_root)
        for module_name in list(sys.modules):
            if module_name == "jetracer" or module_name.startswith("jetracer."):
                del sys.modules[module_name]
        from jetracer.nvidia_racecar import NvidiaRacecar

from jetcam.csi_camera import CSICamera


print("✅ Setup imports hoàn tất")
print("Python kernel:", sys.executable)
print("Project:", PROJECT_ROOT)
print("Chế độ:", "THU DATASET / MANUAL" if COLLECTION_ONLY else "Kiểm tra model ở mục 3")
print("Build:", LIVE_BUILD)
'''


HARDWARE = r'''# ============================================================
# 2. INITIALIZE CAR AND CAMERA (NO UI YET)
# ============================================================
INITIAL_THROTTLE_GAIN = 1.00
INITIAL_STEERING_GAIN = -1.00
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 360

car_ready = (
    _previous_car is not None
    and hasattr(_previous_car, "throttle_motor")
    and hasattr(_previous_car, "steering_motor")
)

if car_ready:
    car = _previous_car
    print("✅ Tái sử dụng đối tượng xe")
else:
    car = NvidiaRacecar()
    print("✅ Đã khởi tạo xe")

car.throttle = 0.0
if getattr(car, "throttle_motor", None) is not None:
    # An unchanged trait may not notify the ServoKit observer after a restart.
    car.throttle_motor.throttle = 0.0
car.steering = 0.0
car.throttle_gain = INITIAL_THROTTLE_GAIN
car.steering_gain = INITIAL_STEERING_GAIN

try:
    car.steering_motor.set_pulse_width_range(500, 2500)
    print("✅ PWM lái: 500–2500 µs")
except Exception as error:
    print("⚠️ Không thể đặt PWM lái:", error)

class LiveCSICamera(CSICamera):
    """Use the JetCam sensor settings, but drop queued frames on slow callbacks."""
    latest_only = False

    def _gst_str(self, *args, **kwargs):
        pipeline = super()._gst_str(*args, **kwargs)
        if pipeline.rstrip().endswith("! appsink"):
            self.latest_only = True
            return pipeline.rstrip() + " max-buffers=1 drop=true sync=false"
        return pipeline


camera_class = LiveCSICamera if callable(getattr(CSICamera, "_gst_str", None)) else CSICamera
camera = camera_class(
    width=CAMERA_WIDTH,
    height=CAMERA_HEIGHT,
    capture_width=1280,
    capture_height=720,
    capture_fps=30,
)
camera.running = False
print("CSI appsink", "latest only" if getattr(camera, "latest_only", False) else "JetCam default")


def _lock_camera_controls_best_effort(capture):
    """Disable exposure/WB automation when the CSI backend exposes controls."""
    controls = []
    for name, auto_property_name, manual_value, value_property_name in (
        (
            "exposure", "CAP_PROP_AUTO_EXPOSURE", 0.25,
            "CAP_PROP_EXPOSURE",
        ),
        (
            "white balance", "CAP_PROP_AUTO_WB", 0.0,
            "CAP_PROP_WB_TEMPERATURE",
        ),
    ):
        auto_property = getattr(cv2, auto_property_name, None)
        value_property = getattr(cv2, value_property_name, None)
        if auto_property is None or value_property is None:
            controls.append((name, False, 0.0))
            continue
        current_value = capture.get(value_property)
        auto_locked = bool(capture.set(auto_property, manual_value))
        value_locked = False
        if auto_locked and np.isfinite(current_value) and current_value != 0.0:
            value_locked = bool(capture.set(value_property, current_value))
        controls.append((name, auto_locked and value_locked, current_value))
    return controls


camera_control_status = _lock_camera_controls_best_effort(camera.cap)

print("✅ Camera CSI đã khởi tạo; xe đang STOP")
print("Camera output raw: {}x{}".format(
    CAMERA_WIDTH, CAMERA_HEIGHT
))
for control_name, locked, control_value in camera_control_status:
    if locked:
        print("✅ Đã khóa {} tại {}".format(control_name, control_value))
    else:
        print(
            "⚠️ Backend CSI không cho khóa {} qua OpenCV; "
            "cần cấu hình nvarguscamerasrc sau khi đo giá trị cố định."
            .format(control_name)
        )
print("Throttle gain:", float(car.throttle_gain))
print("Steering gain:", float(car.steering_gain))
'''


MODEL = r'''# ============================================================
# 3. PREPARE RECORDING PATHS AND OPTIONAL MODEL
# ============================================================
# Reinitializing this cell also stops an existing dashboard before replacing
# its backend/controller or policy configuration. Rerun the dashboard afterward.
_model_setup_shutdown = globals().get("shutdown_dashboard")
if callable(_model_setup_shutdown):
    _model_setup_shutdown(release_camera=False)

from pathlib import Path
MODEL_ROOT = PROJECT_ROOT / "models"
JET5_MODELS = Path.home() / "Dekisugi" / "rl-creep" / "models"
if not (MODEL_ROOT / "mobilenet_v3_small" / "manifest.json").is_file():
    if (JET5_MODELS / "mobilenet_v3_small" / "manifest.json").is_file():
        MODEL_ROOT = JET5_MODELS
if COLLECTION_ONLY is None:
    COLLECTION_ONLY = not (MODEL_ROOT / "mobilenet_v3_small" / "manifest.json").is_file()
SIGN_MODELS = next((root for root in (MODEL_ROOT, JET5_MODELS)
                    if (root / "jet5-signals.onnx").is_file() and (root / "signals.json").is_file()), None)
THROTTLE_POLICY_MODE = "off"  # "off", "shadow", "active"; apply by rerunning setup.
# Để so A/B, lưu policy thử nghiệm tên riêng, ví dụ throttle_policy_contact.json.
THROTTLE_POLICY_PATH = MODEL_ROOT / "throttle_policy.json"
BENCHMARK_LIVE_SUMMARY = False  # Opt in only to compare the live statistics overhead.
ON_CAR_LEARNING = False  # Enable selecting one throttle trial while stopped.
throttle_policy = None
on_car_learner = None
adjust_on_car_risk = None
backend = None
drive_controller = None
registry = None
BenchmarkRun = None
AUTO_AVAILABLE = False
if not COLLECTION_ONLY:
    from runtime.registry import ModelRegistry
    from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
    from runtime.benchmark import BenchmarkRun

    if THROTTLE_POLICY_MODE not in ("off", "shadow", "active"):
        raise ValueError("THROTTLE_POLICY_MODE phải là off, shadow hoặc active")
    if THROTTLE_POLICY_MODE != "off":
        from runtime.throttle_policy import ThrottlePolicy
        # Invalid/missing policy raises before AUTO can be enabled.
        throttle_policy = ThrottlePolicy.load(THROTTLE_POLICY_PATH)

    registry = ModelRegistry(MODEL_ROOT)
    drive_controller = AdaptiveDriveController(
        min_throttle=0.0, max_throttle=0.0, **SPEEDTRACK_CONTROLLER_OPTIONS
    )

DATASET_ROOT = (
    PROJECT_ROOT
    / "dataset"
    / "track_lane_dataset"
    / "dataset_steering"
)
RECORDS_ROOT = PROJECT_ROOT / "records"
SNAPSHOTS_ROOT = RECORDS_ROOT / "snapshots"
BENCHMARK_ROOT = RECORDS_ROOT / "benchmarks"

DATASET_ROOT.mkdir(parents=True, exist_ok=True)
RECORDS_ROOT.mkdir(parents=True, exist_ok=True)
SNAPSHOTS_ROOT.mkdir(parents=True, exist_ok=True)
if ON_CAR_LEARNING and not COLLECTION_ONLY:
    from runtime.on_car_learning import OnCarLearner
    from runtime.on_car_throttle import adjust_trial_risk as adjust_on_car_risk
    on_car_learner = OnCarLearner(RECORDS_ROOT / "on_car_learning.json")

if COLLECTION_ONLY:
    print("✅ Sẵn sàng thu dataset bằng tay cầm; AUTO đã khóa, không nạp model")
else:
    print("✅ Runtime đã sẵn sàng; chọn model và bấm Nạp model ở dashboard")
    print("Models:", MODEL_ROOT)
print("Dataset:", DATASET_ROOT)
print("Validation records:", RECORDS_ROOT)
'''


DASHBOARD = r'''# ============================================================
# 4. OUTPUT: INTERACTIVE CAMERA / MANUAL / AUTO / RECORD
# ============================================================
from datetime import timezone
import json
from uuid import uuid4

# Chạy lại riêng cell này vẫn an toàn: dashboard cũ được tháo callback trước.
_previous_dashboard_shutdown = globals().get("shutdown_dashboard")
if callable(_previous_dashboard_shutdown):
    try:
        _previous_dashboard_shutdown(release_camera=False)
    except Exception:
        pass


MODE_STOP = "STOP"
MODE_MANUAL = "MANUAL"
MODE_AUTO = "AUTO"
MODE_BACKUP = "BACKUP"
BACKUP_DURATION = .45
BACKUP_GAP = .16
AUTO_AVAILABLE = not COLLECTION_ONLY and backend is not None and drive_controller is not None
# Snapshot setup configuration: editing globals cannot toggle a moving dashboard.
_dashboard_policy_mode = "off" if COLLECTION_ONLY else globals().get("THROTTLE_POLICY_MODE", "off")
_dashboard_throttle_policy = globals().get("throttle_policy")
_dashboard_policy_identity = dict(_dashboard_throttle_policy.identity) if _dashboard_throttle_policy is not None else {}
_dashboard_live_summary = bool(globals().get("BENCHMARK_LIVE_SUMMARY", False))
_dashboard_learner = None if COLLECTION_ONLY else globals().get("on_car_learner")
_dashboard_adjust_trial = globals().get("adjust_on_car_risk")
_armed_on_car_trial = None
if _dashboard_policy_mode not in ("off", "shadow", "active"):
    raise ValueError("THROTTLE_POLICY_MODE phải là off, shadow hoặc active")
if _dashboard_policy_mode != "off" and _dashboard_throttle_policy is None:
    raise RuntimeError("Chưa nạp throttle policy; chạy lại các cell setup trước dashboard")
_model_generation = globals().get("_model_generation", 0)
_benchmark_run = None
_benchmark_pending = None
_benchmark_last_summary = None
_watchdog_stop = threading.Event()
try:
    from runtime import camera_alignment as _camera_alignment_module
except ImportError:
    _camera_alignment_module = None

_camera_alignment_root = RECORDS_ROOT / "camera_alignment"
_camera_intrinsics_path = _camera_alignment_root / "intrinsics.json"
_camera_calibration = None
_camera_measurement = None
_camera_samples = []
_camera_sample_size = None
_camera_setup_busy = False
_camera_setup_message = "Chưa có hiệu chuẩn."
if _camera_alignment_module is None:
    _camera_setup_message = "Cần chép runtime/camera_alignment.py lên xe."
elif _camera_intrinsics_path.is_file():
    try:
        saved = json.loads(_camera_intrinsics_path.read_text(encoding="utf-8"))
        if not isinstance(saved, dict) or not saved.get("calibration_id"):
            raise ValueError("Thiếu mã hiệu chuẩn")
        saved["calibration"] = _camera_alignment_module.validate_calibration(saved.get("calibration"))
        _camera_calibration = saved
        _camera_setup_message = "Đã nạp hiệu chuẩn. Đặt bảng phẳng rồi bấm Đo góc camera."
    except (OSError, ValueError):
        _camera_setup_message = "Không đọc được hiệu chuẩn. Hãy lấy mẫu lại."

PREVIEW_FPS = 6.0  # Limit Jupyter traffic independently of the control loop.
PREVIEW_JPEG_QUALITY = 65
DATASET_JPEG_QUALITY = 90
STEERING_MAX_DEG = 30.0
MODEL_INSTABILITY_STOP = 0.95
MODEL_INSTABILITY_STOP_FRAMES = 8
MODEL_INSTABILITY_RESUME = 0.60
MODEL_INSTABILITY_RESUME_FRAMES = 10
LOW_CONTROL_FPS = 5.0
MAX_COMMAND_GAP_SECONDS = 0.5
BASE_STEERING_RATE_LIMIT = 2.40

if drive_controller is not None:
    drive_controller.steering_rate_limit = BASE_STEERING_RATE_LIMIT

_state_lock = threading.RLock()
_state = {
    "mode": MODE_STOP,
    "neutral_since": time.monotonic(),
    "backup_confirmed": None,
    "backup_deadline": None,
    "backup_lockout": 0.,
    "rescan_until": 0.,
    "camera_stamp": None,
    "gamepad_connected": False,
    "last_preview_time": 0.0,
    "last_control_time": None,
    "control_fps": 0.0,
    "frame_sequence": 0,
    "instability_count": 0,
    "stability_count": 0,
    "safety_stop": False,
    "last_raw_frame": None,
    "last_display_frame": None,
    "telemetry": {},
    "shutdown": False,
    "last_command_time": time.monotonic(),
    "last_benchmark_preview": 0.0,
    "policy_previous_raw": None,
    "policy_applied_steering": 0.0,
    "policy_applied_throttle": 0.0,
    "on_car_trace": [],
}

_record = {
    "active": False,
    "dataset": False,
    "video": False,
    "log": False,
    "session_dir": None,
    "images_dir": None,
    "csv_file": None,
    "csv_writer": None,
    "video_writer": None,
    "video_frame_index": 0,
    "video_fps": 10.0,
    "sample_index": 0,
    "written_count": 0,
    "start_time": 0.0,
    "next_sample_time": 0.0,
    "interval": 0.1,
    "mode": MODE_STOP,
    "queue": None,
    "thread": None,
    "stop_event": None,
    "dropped_frames": 0,
    "worker_error": "",
}

_gamepad_observers = []


# ------------------------------------------------------------
# Widgets
# ------------------------------------------------------------
camera_view = widgets.Image(
    format="jpeg", width=CAMERA_WIDTH, height=CAMERA_HEIGHT
)
mode_status = widgets.HTML()
_signal_models = globals().get("SIGN_MODELS")
yolo_toggle = widgets.ToggleButton(description="YOLO nền", disabled=_signal_models is None)
yolo_status = widgets.HTML(value="YOLO đang tắt" if _signal_models else "Chưa tìm thấy model YOLO")
yolo_view = widgets.Image(format="jpeg", layout=widgets.Layout(width="420px"))
_live_signs = None
_last_yolo_result = None


def _set_yolo(change):
    global _live_signs, _last_yolo_result
    if not change["new"]:
        if _live_signs is not None:
            _live_signs.close()
        yolo_status.value = "YOLO đang tắt"
        yolo_view.value = b""
        return
    if _live_signs is not None and _live_signs.thread.is_alive():
        yolo_toggle.value = False
        yolo_status.value = "Đợi lượt YOLO trước kết thúc rồi bật lại"
        return
    try:
        from runtime.live_signs import LiveSigns
        _live_signs = LiveSigns(_signal_models, RECORDS_ROOT / "signals")
        _last_yolo_result = None
        yolo_status.value = "Đang nạp YOLO"
    except Exception as error:
        yolo_toggle.value = False
        yolo_status.value = html.escape(str(error))


yolo_toggle.observe(_set_yolo, names="value")


def _update_yolo_preview(frame, frame_id, captured, timestamp):
    global _last_yolo_result
    if not yolo_toggle.value or _live_signs is None:
        return
    try:
        _live_signs.submit(frame, frame_id, captured, timestamp)
        result = _live_signs.result
        if result is not _last_yolo_result:
            yolo_status.value = html.escape(result[0])
            yolo_view.value = result[1] or b""
            _last_yolo_result = result
    except Exception as error:
        _live_signs.close()
        _log("Lỗi hiển thị YOLO: {}".format(error))
camera_status = widgets.HTML(value="<b>📷 Camera:</b> đang khởi động...")
telemetry_status = widgets.HTML()
record_status = widgets.HTML(value="<b>⚪ Record:</b> chưa ghi")
gamepad_status = widgets.HTML(value="<b>🎮 Tay cầm:</b> chưa kích hoạt")

btn_stop = widgets.Button(
    description="🛑 DỪNG KHẨN CẤP", button_style="danger",
    layout=widgets.Layout(width="210px", height="44px"),
)
btn_manual = widgets.Button(
    description="🎮 MANUAL", button_style="info",
    layout=widgets.Layout(width="150px", height="44px"),
)
btn_auto = widgets.Button(
    description="🤖 AUTO", button_style="success",
    disabled=not AUTO_AVAILABLE,
    layout=widgets.Layout(width="150px", height="44px"),
)
model_selector = widgets.Dropdown(
    options=[("Chưa có model", "")], description="Model",
    layout=widgets.Layout(width="430px"), disabled=registry is None,
)
btn_load_model = widgets.Button(
    description="Nạp model (STOP)", disabled=registry is None,
)
model_status = widgets.HTML(value="<b>Model:</b> chưa nạp; AUTO đã khóa")
throttle_policy_status = widgets.HTML()
lane_assist_toggle = widgets.Checkbox(
    value=False, disabled=True, description="Hỗ trợ bám làn xe 5", indent=False)
follow_signs_toggle = widgets.Checkbox(
    value=False, disabled=True, description="Đi theo biển (thử nghiệm, ga ≤ 0.12)", indent=False,
    layout=widgets.Layout(width="420px"))
auto_record_toggle = widgets.Checkbox(
    value=True, disabled=True, description="Tự ghi khi AUTO (xe 5)", indent=False)
rear_clear = widgets.Checkbox(
    value=False, disabled=True, description="Xe đã dừng, tôi đã kiểm tra phía sau trống",
    indent=False, layout=widgets.Layout(width="405px"))
btn_backup = widgets.Button(description="Lùi 1 nhịp", disabled=True, button_style="warning")
backup_status = widgets.HTML()
_assist_factory = None
_lane_assist = None
benchmark_track = widgets.Text(value="speedtrack", description="Track")
benchmark_observed = widgets.Checkbox(
    value=False, description="Có người ghi đầy đủ vòng/chạm vạch/can thiệp",
    indent=False,
)
btn_benchmark_start = widgets.Button(description="Bắt đầu lượt chạy", button_style="success")
btn_benchmark_finish = widgets.Button(description="Kết thúc + STOP")
btn_benchmark_lap = widgets.Button(description="Qua vạch / hết vòng")
btn_benchmark_sector = widgets.Button(description="Qua mốc đoạn")
btn_benchmark_contact = widgets.Button(description="Chạm vạch", button_style="warning")
btn_benchmark_intervention = widgets.Button(description="Can thiệp + STOP", button_style="danger")
btn_prepare_trial = widgets.Button(description="Chuẩn bị thử ga")
on_car_status = widgets.HTML(value="<b>Học trên xe:</b> chọn lượt khi STOP")
benchmark_status = widgets.HTML(value="<b>Benchmark:</b> chưa có lượt chạy")
btn_shutdown = widgets.Button(
    description="Tắt dashboard/camera", layout=widgets.Layout(width="210px")
)

gamepad = widgets.Controller(index=0)
btn_gamepad_connect = widgets.Button(
    description="Kích hoạt tay cầm", button_style="success",
    layout=widgets.Layout(width="210px"),
)
manual_max_throttle = widgets.FloatSlider(
    value=0.35, min=0.0, max=1.00, step=0.01,
    description="Ga tay tối đa", continuous_update=False,
    layout=widgets.Layout(width="430px"),
)
manual_steering_scale = widgets.FloatSlider(
    value=1.0, min=0.2, max=1.0, step=0.05,
    description="Biên lái tay", continuous_update=False,
    layout=widgets.Layout(width="430px"),
)
auto_max_throttle = widgets.FloatSlider(
    value=0.0, min=0.0, max=1.00, step=0.01,
    disabled=not AUTO_AVAILABLE,
    description="Auto max throttle", continuous_update=False,
    layout=widgets.Layout(width="430px"),
)
auto_min_throttle = widgets.FloatSlider(
    value=0.22, min=0.0, max=1.00, step=0.01,
    disabled=not AUTO_AVAILABLE,
    description="Auto min throttle", continuous_update=False,
    layout=widgets.Layout(width="430px"),
)
steering_rate_selector = widgets.Dropdown(
    options=[("2.40 (baseline)", BASE_STEERING_RATE_LIMIT), ("3.00 (thử nghiệm)", 3.00)],
    value=BASE_STEERING_RATE_LIMIT, disabled=True, description="Lái tối đa/s",
    layout=widgets.Layout(width="430px"),
)
shadow_floor_preset = widgets.Dropdown(
    options=[("{:.2f}".format(floor), floor) for floor in (0.60, 0.65, 0.70, 0.75, 0.80, 0.85)],
    value=0.60, disabled=True, description="Sàn ga thử",
)
btn_apply_shadow_floor = widgets.Button(description="Áp dải ga (trần 1.00)", disabled=True,
                                      layout=widgets.Layout(width="185px"))
camera_square_mm = widgets.BoundedFloatText(
    value=(_camera_calibration["calibration"]["square_size_mm"] if _camera_calibration else 20.0),
    min=5.0, max=100.0, step=0.1, description="Cạnh ô (mm)",
)
btn_camera_sample = widgets.Button(description="Lấy mẫu")
btn_camera_calibrate = widgets.Button(description="Hiệu chuẩn")
btn_camera_reset_samples = widgets.Button(description="Xóa mẫu")
btn_camera_measure = widgets.Button(description="Đo góc camera", button_style="primary")
camera_alignment_status = widgets.Label(value=_camera_setup_message)
record_dataset = widgets.Checkbox(
    value=True, description="Dataset raw + labels.csv (chỉ MANUAL)", indent=False
)
record_video = widgets.Checkbox(
    value=False, description="Video overlay", indent=False
)
record_log = widgets.Checkbox(
    value=True, description="Telemetry CSV", indent=False
)
_manual_record_options = None


def _sync_record_mode(mode):
    global _manual_record_options
    if mode in (MODE_AUTO, MODE_BACKUP):
        if _manual_record_options is None:
            _manual_record_options = (record_dataset.value, record_video.value)
            if record_dataset.value:
                record_video.value = True
        record_dataset.value = False
        record_dataset.disabled = True
    elif _manual_record_options is not None:
        record_dataset.disabled = False
        record_dataset.value, record_video.value = _manual_record_options
        _manual_record_options = None


record_fps = widgets.FloatSlider(
    value=10.0, min=1.0, max=20.0, step=1.0,
    description="Record FPS", continuous_update=False,
    layout=widgets.Layout(width="430px"),
)
btn_record_start = widgets.Button(
    description="🔴 BẮT ĐẦU RECORD", button_style="success",
    layout=widgets.Layout(width="210px", height="42px"),
)
btn_record_stop = widgets.Button(
    description="⏹ DỪNG RECORD", button_style="danger", disabled=True,
    layout=widgets.Layout(width="190px", height="42px"),
)
btn_snapshot = widgets.Button(
    description="📸 LƯU FRAME RAW",
    layout=widgets.Layout(width="190px", height="42px"),
)
event_output = widgets.Output(
    layout=widgets.Layout(
        border="1px solid #ddd", height="150px", overflow="auto"
    )
)


def _clip(value, lower=-1.0, upper=1.0):
    return max(lower, min(upper, float(value)))


def _fmt(value, digits=3):
    if value is None:
        return ""
    try:
        return ("{:." + str(digits) + "f}").format(float(value))
    except Exception:
        return ""


def _log(message):
    with event_output:
        print("{}  {}".format(datetime.now().strftime("%H:%M:%S"), message))


def _refresh_models():
    if registry is None:
        return
    try:
        manifests = registry.list_models()
        model_selector.options = [
            (item.get("display_name", item["model_id"]), item["model_id"])
            for item in manifests
        ] or [("Chưa có model export trong models/", "")]
    except Exception as error:
        model_status.value = "Không đọc được model: {}".format(error)


def _effective_throttle_policy_mode(active_backend):
    if (COLLECTION_ONLY or active_backend is None
            or active_backend.manifest.get("model_id") != "pilotnet"
            or active_backend.manifest.get("approach") != "steering"):
        return "off"
    return _dashboard_policy_mode


def _throttle_policy_settings(active_backend):
    mode = _effective_throttle_policy_mode(active_backend)
    settings = dict(_dashboard_policy_identity) if mode != "off" else {}
    settings["mode"] = mode
    return settings


def _update_throttle_policy_status(active_backend, status="ready", recommendation=None, applied=0.0):
    mode = _effective_throttle_policy_mode(active_backend)
    if mode == "off":
        detail = "adaptive baseline"
        if _dashboard_policy_mode != "off":
            detail += "; policy chỉ dùng cho PilotNet (cấu hình {})".format(_dashboard_policy_mode)
    else:
        detail = "{}; risk đề xuất {}, áp dụng {}".format(status, _fmt(recommendation) or "--", _fmt(applied))
        detail += "; đặt min {}, max {} khi STOP".format(
            _fmt(_dashboard_policy_identity.get("min_throttle")),
            _fmt(_dashboard_policy_identity.get("max_throttle")),
        )
        detail += "; policy {}".format(str(_dashboard_policy_identity.get("sha256", "unknown"))[:12])
    throttle_policy_status.value = (
        "<b>RL ga:</b> {} — {}<br>Đổi mode/path tại cell MODEL rồi chạy lại setup và dashboard."
        .format(mode, detail)
    )


def _can_edit_shadow_settings():
    return (AUTO_AVAILABLE and not _state["shutdown"] and _state["mode"] == MODE_STOP
            and _benchmark_run is None and _benchmark_pending is None
            and _effective_throttle_policy_mode(backend) == "shadow")


def _on_steering_rate_change(change):
    with _state_lock:
        if drive_controller is None:
            return
        if _can_edit_shadow_settings():
            drive_controller.steering_rate_limit = change["new"]
        else:
            steering_rate_selector.value = drive_controller.steering_rate_limit


def _apply_shadow_floor(button=None):
    with _state_lock:
        if not _can_edit_shadow_settings():
            return
        auto_max_throttle.value = 1.0
        auto_min_throttle.value = shadow_floor_preset.value
    _log("Đã đặt ga {:.2f}–1.00; xe đang STOP".format(auto_min_throttle.value))


def _can_use_camera_alignment():
    return (_camera_alignment_module is not None and not _camera_setup_busy
            and not _state["shutdown"] and _state["mode"] == MODE_STOP
            and _benchmark_run is None and _benchmark_pending is None)


def _sync_benchmark_controls():
    busy = _benchmark_run is not None or _benchmark_pending is not None
    stopped = _state["shutdown"]
    auto_max_throttle.disabled = busy or stopped or not AUTO_AVAILABLE
    auto_min_throttle.disabled = busy or stopped or not AUTO_AVAILABLE
    lane_assist_toggle.disabled = (busy or stopped or not AUTO_AVAILABLE or
                                   _assist_factory is None or _state["mode"] != MODE_STOP)
    auto_record_toggle.disabled = lane_assist_toggle.disabled
    follow_signs_toggle.disabled = lane_assist_toggle.disabled
    rear_clear.disabled = lane_assist_toggle.disabled
    btn_backup.disabled = rear_clear.disabled or not rear_clear.value
    shadow_disabled = not _can_edit_shadow_settings()
    steering_rate_selector.disabled = shadow_disabled
    shadow_floor_preset.disabled = shadow_disabled
    btn_apply_shadow_floor.disabled = shadow_disabled
    camera_disabled = not _can_use_camera_alignment()
    camera_square_mm.disabled = camera_disabled
    btn_camera_sample.disabled = camera_disabled
    btn_camera_calibrate.disabled = (camera_disabled or len(_camera_samples)
                                     < _camera_alignment_module.MIN_CALIBRATION_SAMPLES)
    btn_camera_reset_samples.disabled = camera_disabled or not _camera_samples
    btn_camera_measure.disabled = camera_disabled or _camera_calibration is None
    benchmark_track.disabled = busy or stopped
    benchmark_observed.disabled = busy or stopped
    btn_prepare_trial.disabled = busy or stopped or _state["mode"] != MODE_STOP or not AUTO_AVAILABLE


def _on_car_context(active_backend, minimum, maximum):
    return {
        "track_label": benchmark_track.value.strip(),
        "camera_size": [CAMERA_WIDTH, CAMERA_HEIGHT],
        "model": active_backend.identity,
        "policy_sha256": _dashboard_policy_identity.get("sha256"),
        "min_throttle": minimum,
        "max_throttle": maximum,
        "steering_gain": float(car.steering_gain),
        "throttle_gain": float(car.throttle_gain),
        "controller": {key: value for key, value in vars(drive_controller).items()
                       if not key.startswith("_") and key not in ("min_throttle", "max_throttle")},
    }


def _prepare_on_car_trial(button=None):
    global _armed_on_car_trial
    with _state_lock:
        if _dashboard_learner is None or _state["shutdown"] or _state["mode"] != MODE_STOP:
            return
        _armed_on_car_trial = None
        maximum = float(auto_max_throttle.value)
        minimum = min(float(auto_min_throttle.value), maximum)
        if (not benchmark_observed.value or maximum <= minimum or not benchmark_track.value.strip()
                or _effective_throttle_policy_mode(backend) != "active"
                or not _dashboard_throttle_policy.supports_limits(minimum, maximum)):
            on_car_status.value = "Chọn PilotNet, RL active, đúng giới hạn ga và tick ghi quan sát."
            return
        context = _on_car_context(backend, minimum, maximum)
        try:
            profile = _dashboard_learner.choose(context)
        except (OSError, ValueError) as error:
            _log("Không chuẩn bị được lượt học: {}".format(error))
            on_car_status.value = "Không đọc được trạng thái học. Xe đang STOP."
            return
        _armed_on_car_trial = {"version": 1, "profile": profile, "context": context}
        on_car_status.value = "<b>Đã chọn:</b> {}. Bật AUTO rồi bắt đầu benchmark.".format(profile)


def _finish_benchmark(reason="completed", run=None):
    global _benchmark_run, _benchmark_last_summary
    with _state_lock:
        if run is None:
            run = _benchmark_run
        if run is _benchmark_run:
            _benchmark_run = None
        _sync_benchmark_controls()
        if run is None:
            return
    try:
        summary = run.finish(reason=reason)
        _benchmark_last_summary = summary
        if _benchmark_run is None and _benchmark_pending is None:
            benchmark_status.value = (
                "<b>Đã lưu:</b> {} — {}. Chạy cell cuối để so sánh."
                .format(run.run_id, reason)
            )
        _log("Benchmark đã lưu: {}".format(run.run_dir))
    except Exception as error:
        benchmark_status.value = "<b>Không hoàn tất file benchmark:</b> {}".format(error)
        _log("Benchmark chưa hoàn tất; giữ các file đã ghi để kiểm tra: {}".format(error))
        return
    trial = run.metadata["settings"].get("on_car_learning")
    if trial is not None and _dashboard_learner is not None:
        try:
            saved = _dashboard_learner.record(trial["context"], trial["profile"], run.run_id, summary)
            on_car_status.value = (
                "Đã ghi kết quả. Chọn lượt mới khi STOP." if saved
                else "Lượt này thiếu dữ liệu đánh giá hoặc đã được ghi."
            )
        except (OSError, ValueError) as error:
            on_car_status.value = "Benchmark đã lưu. Không cập nhật được trạng thái học."
            _log("Lỗi lưu kết quả học: {}".format(error))


def _load_selected_model(button=None):
    global backend, AUTO_AVAILABLE, _model_generation, _assist_factory
    _set_mode(MODE_STOP, "model_change")
    with _state_lock:
        _model_generation += 1
        backend = None
        _assist_factory = None
        lane_assist_toggle.value = False
        lane_assist_toggle.disabled = True
        auto_record_toggle.disabled = True
        follow_signs_toggle.value = False
        follow_signs_toggle.disabled = True
        rear_clear.disabled = btn_backup.disabled = True
        AUTO_AVAILABLE = False
        btn_auto.disabled = True
        auto_max_throttle.value = 0.0
        auto_max_throttle.disabled = True
        auto_min_throttle.disabled = True
        steering_rate_selector.disabled = True
        shadow_floor_preset.disabled = True
        btn_apply_shadow_floor.disabled = True
        if drive_controller is not None:
            drive_controller.steering_rate_limit = BASE_STEERING_RATE_LIMIT
        steering_rate_selector.value = BASE_STEERING_RATE_LIMIT
        try:
            if registry is None or not model_selector.value:
                raise RuntimeError("Chưa có model export; kiểm tra models/manifest.json")
            candidate = registry.load(model_selector.value)
            # Verify a real prediction before enabling AUTO; the vehicle stays stopped.
            warmup = _state["last_raw_frame"]
            if warmup is None:
                warmup = np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8)
            if candidate.manifest.get("approach") == "steering":
                candidate.predict(warmup)
            if candidate.manifest["model_id"] == "mobilenet_v3_small":
                from runtime.jet5_lane import Jet5LaneAssist, JET5_LANE_SHA256, ASSIST_VERSION
                if candidate.identity.get("onnx_sha256") == JET5_LANE_SHA256:
                    if ASSIST_VERSION != 10:
                        raise RuntimeError("Sai phiên bản runtime. Khởi động lại kernel trong live-v10.")
                    Jet5LaneAssist(follow_signs=True)  # Check sign module before enabling AUTO.
                    _assist_factory = Jet5LaneAssist
                    lane_assist_toggle.value = True
                    auto_min_throttle.value = .10
            backend = candidate
            AUTO_AVAILABLE = True
            btn_auto.disabled = False
            auto_max_throttle.disabled = False
            auto_min_throttle.disabled = False
            _sync_benchmark_controls()
            model_status.value = "<b>Model:</b> {} — {}".format(
                candidate.manifest.get("display_name", candidate.manifest["model_id"]), ", ".join(candidate.providers)
            )
            if _assist_factory is not None:
                model_status.value += " · <b>Jet5 V10</b>"
            elif candidate.manifest["model_id"] == "mobilenet_v3_small":
                model_status.value += " · <b>Model khác xe 5, V10 tắt</b>"
            _update_throttle_policy_status(candidate)
            _log("Đã nạp {}; xe vẫn STOP, Auto max throttle = 0".format(model_selector.value))
        except Exception as error:
            _set_car(0.0, 0.0)
            _update_throttle_policy_status(None)
            model_status.value = "<b>Nạp model thất bại; AUTO khóa:</b> {}".format(error)
            _log("Nạp model thất bại: {}".format(error))


def _start_benchmark(button=None):
    global _benchmark_run, _benchmark_pending, _armed_on_car_trial
    with _state_lock:
        if _benchmark_run is not None or _benchmark_pending is not None:
            _log("Lượt benchmark đang chạy; kết thúc trước khi bắt đầu lượt mới")
            return
        if _state["mode"] != MODE_AUTO or backend is None or BenchmarkRun is None:
            _log("Benchmark cần model đã nạp và chế độ AUTO")
            return
        generation = _model_generation
        selected_backend = backend
        request_token = object()
        _benchmark_pending = request_token
        _sync_benchmark_controls()
        max_limit = float(auto_max_throttle.value)
        if _lane_assist is not None and _lane_assist.signs is not None:
            max_limit = min(max_limit, .12)
        min_limit = min(float(auto_min_throttle.value), max_limit)
        drive_controller.set_throttle_limits(min_limit, max_limit)
        settings = {
            "track_label": benchmark_track.value,
            "camera_width": CAMERA_WIDTH, "camera_height": CAMERA_HEIGHT,
            "min_throttle": min_limit,
            "max_throttle": max_limit,
            "steering_gain": float(car.steering_gain),
            "throttle_gain": float(car.throttle_gain),
            "steering_controller_gain": drive_controller.steering_gain,
            "steering_rate_limit": drive_controller.steering_rate_limit,
            "controller": {
                key: value for key, value in vars(drive_controller).items()
                if not key.startswith("_") and isinstance(value, (str, int, float, bool))
            },
            "build": LIVE_BUILD,
            "jet5_lane_assist": _lane_assist is not None,
            "jet5_follow_signs": _lane_assist is not None and _lane_assist.signs is not None,
            "benchmark_live_summary": _dashboard_live_summary,
            "throttle_policy": _throttle_policy_settings(selected_backend),
        }
        if _camera_measurement is not None:
            settings["camera_alignment"] = dict(_camera_measurement)
        observed = bool(benchmark_observed.value)
        trial = _armed_on_car_trial
        _armed_on_car_trial = None
        if trial is not None:
            if observed and trial["context"] == _on_car_context(selected_backend, min_limit, max_limit):
                settings["on_car_learning"] = trial
            else:
                on_car_status.value = "Cấu hình đã đổi. Lượt này dùng policy gốc."
    try:
        run = BenchmarkRun(
            BENCHMARK_ROOT, selected_backend, settings,
            event_observation=observed,
        )
        run.event("lap", source="run_start")
        with _state_lock:
            valid = (
                generation == _model_generation and _state["mode"] == MODE_AUTO
                and _benchmark_run is None and _benchmark_pending is request_token
            )
            if valid:
                _benchmark_run = run
                _benchmark_pending = None
                _sync_benchmark_controls()
        if not valid:
            run.finish(reason="start_cancelled_by_mode_change")
            return
        benchmark_status.value = "<b>Đang đo:</b> {}{}".format(
            run.run_id, "" if _dashboard_live_summary else " — xem thống kê khi kết thúc lượt",
        )
        _log("Bắt đầu benchmark tại vạch xuất phát: {}".format(run.run_id))
    except Exception as error:
        _set_mode(MODE_STOP, "benchmark_start_error", expected_generation=generation)
        _log("Không bắt đầu được benchmark: {}".format(error))
    finally:
        with _state_lock:
            if _benchmark_pending is request_token:
                _benchmark_pending = None
            _sync_benchmark_controls()


def _benchmark_event(kind):
    if kind == "intervention":
        _set_mode(MODE_STOP, "intervention")
        return
    with _state_lock:
        run = _benchmark_run
        generation = _model_generation
        if run is None:
            _log("Chưa bắt đầu benchmark")
            return
    try:
        run.event(kind)
        _log("Đã ghi sự kiện: {}".format(kind))
        trial = run.metadata["settings"].get("on_car_learning")
        if kind == "line_contact" and trial is not None and trial["profile"] != "baseline":
            _set_mode(MODE_STOP, "trial_contact", expected_generation=generation)
    except RuntimeError:
        _log("Lượt benchmark vừa kết thúc; sự kiện không được thêm")


def _set_car(steering, throttle, reassert_neutral=False):
    steering = _clip(steering)
    throttle = _clip(throttle)
    with _state_lock:
        if throttle == 0.0:
            car.throttle = 0.0
            # Traitlets does not re-send an unchanged value. Reassert neutral
            # on mode transitions, without repeated I2C writes on every preview.
            if reassert_neutral and getattr(car, "throttle_motor", None) is not None:
                car.throttle_motor.throttle = 0.0
        car.steering = steering
        if throttle != 0.0:
            car.throttle = throttle
    return steering, throttle


def _update_mode_status(extra=""):
    mode = _state["mode"]
    colors = {MODE_STOP: "red", MODE_MANUAL: "#0b70c9", MODE_AUTO: "green",
              MODE_BACKUP: "#ae5300"}
    text = "<b style='color:{};font-size:18px'>MODE: {}</b>".format(
        colors.get(mode, "black"), mode
    )
    if extra:
        text += " — " + str(extra)
    mode_status.value = text


# ------------------------------------------------------------
# Gamepad
# ------------------------------------------------------------
def _unbind_gamepad():
    global _gamepad_observers
    for axis, callback in _gamepad_observers:
        try:
            axis.unobserve(callback, names="value")
        except Exception:
            pass
    _gamepad_observers = []
    _state["gamepad_connected"] = False


def _axis_value(index):
    if len(gamepad.axes) <= index:
        return 0.0
    return float(gamepad.axes[index].value)


def _apply_manual_axes(change=None):
    if _state["mode"] != MODE_MANUAL:
        return
    steering_axis = _axis_value(2)
    throttle_axis = -_axis_value(1)
    if abs(steering_axis) < 0.05:
        steering_axis = 0.0
    if abs(throttle_axis) < 0.08:
        throttle_axis = 0.0
    steering = _clip(steering_axis * float(manual_steering_scale.value))
    throttle = _clip(throttle_axis * float(manual_max_throttle.value))
    with _state_lock:
        if _state["mode"] == MODE_MANUAL and not _state["shutdown"]:
            _set_car(steering, throttle)


def _connect_gamepad(button=None):
    global _gamepad_observers
    _unbind_gamepad()
    if len(gamepad.axes) < 3:
        gamepad_status.value = (
            "<b style='color:red'>🎮 Chưa thấy đủ trục tay cầm.</b> "
            "Xoay hai cần rồi bấm lại."
        )
        _log("Không thể kích hoạt tay cầm: cần ít nhất 3 axes")
        return
    gamepad.axes[2].observe(_apply_manual_axes, names="value")
    gamepad.axes[1].observe(_apply_manual_axes, names="value")
    _gamepad_observers = [
        (gamepad.axes[2], _apply_manual_axes),
        (gamepad.axes[1], _apply_manual_axes),
    ]
    _state["gamepad_connected"] = True
    gamepad_status.value = (
        "<b style='color:green'>🎮 Tay cầm đã kích hoạt</b> — "
        "cần trái: tiến/lùi, cần phải: bẻ lái"
    )
    _log("Đã kích hoạt tay cầm")


def _on_gamepad_connection(change):
    if bool(change.get("new")):
        return
    _unbind_gamepad()
    gamepad_status.value = (
        "<b style='color:red'>🎮 Tay cầm đã ngắt kết nối</b>"
    )
    if _state["mode"] == MODE_MANUAL:
        _set_mode(MODE_STOP, "mất kết nối tay cầm")


# ------------------------------------------------------------
# Recorder: raw training images are only allowed in MANUAL mode.
# ------------------------------------------------------------
CSV_FIELDS = [
    "sample_index", "frame_id", "timestamp", "frame_monotonic_seconds",
    "control_applied_monotonic_seconds", "control_latency_seconds",
    "elapsed_seconds", "video_frame_index", "video_time_seconds",
    "video_log_offset_seconds", "record_dropped_frames", "image_file",
    "steering_normalized", "steering_angle_est_deg", "steering_gain",
    "throttle_normalized", "throttle_gain", "control_mode",
    "raw_model_steering", "filtered_model_steering",
    "model_instability", "curve_demand", "target_throttle",
    "control_fps", "safety_stop",
    "model_id", "benchmark_run_id", "preprocess_ms", "inference_ms", "postprocess_ms", "total_ms",
    "live_build", "lane_assist", "edge_source", "edge_risk", "edge_preview",
    "shoulder_x46", "divider_x46", "left_border_x46", "waiting_for_sign",
    "sign_stage", "sign_direction", "sign_x", "sign_height", "sign_yaw_deg", "turn_request",
    "sign_age_ms", "turn_entry", "border_across_exit", "corner_x", "corner_y", "straight_hold",
]


def _close_record_files():
    video_writer = _record.get("video_writer")
    if video_writer is not None:
        try:
            video_writer.release()
        except Exception:
            pass
    csv_file = _record.get("csv_file")
    if csv_file is not None:
        try:
            csv_file.flush()
            csv_file.close()
        except Exception:
            pass
    _record["video_writer"] = None
    _record["csv_writer"] = None
    _record["csv_file"] = None


def _write_record_packet(packet):
    """Write one atomic video/log sample owned by the recorder thread."""
    sample_index = int(packet["sample_index"])
    frame_id = int(packet["frame_id"])
    frame_time = float(packet["frame_time"])
    elapsed = frame_time - float(_record["start_time"])
    telemetry = packet["telemetry"]
    image_file = ""

    raw_frame = packet.get("raw_frame")
    if _record["dataset"] and raw_frame is not None:
        image_name = "frame_{:06d}.jpg".format(sample_index)
        image_path = _record["images_dir"] / image_name
        saved = cv2.imwrite(
            str(image_path), raw_frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), DATASET_JPEG_QUALITY],
        )
        if not saved:
            raise RuntimeError("Không lưu được {}".format(image_path))
        image_file = "images/" + image_name

    video_frame_index = ""
    video_time_seconds = ""
    video_log_offset_seconds = ""
    video_writer = _record.get("video_writer")
    display_frame = packet.get("display_frame")
    if video_writer is not None and display_frame is not None:
        video_frame_index = int(_record["video_frame_index"])
        video_time = video_frame_index / max(
            float(_record["video_fps"]), 1e-6
        )
        sync_frame = display_frame.copy()
        control_latency = packet["control_applied_time"] - frame_time
        sync_text = "SYNC F{} S{} V{} T{:.3f} L{:.3f}".format(
            frame_id, sample_index, video_frame_index, elapsed,
            control_latency,
        )
        cv2.rectangle(
            sync_frame,
            (0, max(0, sync_frame.shape[0] - 24)),
            (sync_frame.shape[1], sync_frame.shape[0]),
            (0, 0, 0),
            -1,
        )
        cv2.putText(
            sync_frame, sync_text, (8, sync_frame.shape[0] - 7),
            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1,
        )
        video_writer.write(sync_frame)
        _record["video_frame_index"] = video_frame_index + 1
        video_time_seconds = _fmt(video_time, 6)
        video_log_offset_seconds = _fmt(elapsed - video_time, 6)

    row = {
        "sample_index": sample_index,
        "model_id": telemetry.get("model_id", ""),
        "benchmark_run_id": telemetry.get("benchmark_run_id", ""),
        "preprocess_ms": telemetry.get("preprocess_ms", ""),
        "inference_ms": telemetry.get("inference_ms", ""),
        "postprocess_ms": telemetry.get("postprocess_ms", ""),
        "total_ms": telemetry.get("total_ms", ""),
        "live_build": LIVE_BUILD,
        "lane_assist": telemetry.get("lane_assist", ""),
        "edge_source": telemetry.get("edge_source", ""),
        "edge_risk": _fmt(telemetry.get("edge_risk"), 3),
        "edge_preview": telemetry.get("edge_preview", ""),
        "shoulder_x46": _fmt(telemetry.get("shoulder_x46"), 1),
        "divider_x46": _fmt(telemetry.get("divider_x46"), 1),
        "left_border_x46": _fmt(telemetry.get("left_border_x46"), 1),
        "waiting_for_sign": telemetry.get("waiting_for_sign", ""),
        "sign_stage": telemetry.get("sign_stage", ""),
        "sign_direction": telemetry.get("sign_direction", ""),
        "sign_x": telemetry.get("sign_x", ""),
        "sign_height": telemetry.get("sign_height", ""),
        "sign_yaw_deg": _fmt(telemetry.get("sign_yaw_deg"), 2),
        "turn_request": _fmt(telemetry.get("turn_request"), 3),
        "sign_age_ms": _fmt(telemetry.get("sign_age_ms"), 1),
        "turn_entry": telemetry.get("turn_entry", ""),
        "border_across_exit": telemetry.get("border_across_exit", ""),
        "corner_x": telemetry.get("corner_x", ""),
        "corner_y": telemetry.get("corner_y", ""),
        "straight_hold": telemetry.get("straight_hold", ""),
        "frame_id": frame_id,
        "timestamp": packet["timestamp"],
        "frame_monotonic_seconds": _fmt(frame_time, 6),
        "control_applied_monotonic_seconds": _fmt(
            packet["control_applied_time"], 6
        ),
        "control_latency_seconds": _fmt(
            packet["control_applied_time"] - frame_time, 6
        ),
        "elapsed_seconds": _fmt(elapsed, 6),
        "video_frame_index": video_frame_index,
        "video_time_seconds": video_time_seconds,
        "video_log_offset_seconds": video_log_offset_seconds,
        "record_dropped_frames": int(packet["dropped_frames"]),
        "image_file": image_file,
        "steering_normalized": _fmt(packet["steering"], 6),
        "steering_angle_est_deg": _fmt(
            packet["steering"] * STEERING_MAX_DEG, 3
        ),
        "steering_gain": _fmt(packet["steering_gain"], 3),
        "throttle_normalized": _fmt(packet["throttle"], 6),
        "throttle_gain": _fmt(packet["throttle_gain"], 3),
        "control_mode": packet["control_mode"],
        "raw_model_steering": _fmt(telemetry.get("raw_model_steering"), 6),
        "filtered_model_steering": _fmt(
            telemetry.get("filtered_model_steering"), 6
        ),
        "model_instability": _fmt(
            telemetry.get("model_instability"), 6
        ),
        "curve_demand": _fmt(telemetry.get("curve_demand"), 6),
        "target_throttle": _fmt(telemetry.get("target_throttle"), 6),
        "control_fps": _fmt(telemetry.get("control_fps"), 3),
        "safety_stop": str(bool(telemetry.get("safety_stop", False))),
    }
    csv_writer = _record.get("csv_writer")
    if csv_writer is not None:
        csv_writer.writerow(row)
        _record["csv_file"].flush()
    _record["written_count"] = int(_record["written_count"]) + 1


def _open_record_files(frame_size):
    """Keep disk and codec setup off the lock used for steering and STOP."""
    session_dir = _record["session_dir"]
    session_dir.mkdir(parents=True, exist_ok=False)
    if _record["dataset"]:
        _record["images_dir"].mkdir()
    if _record["dataset"] or _record["log"]:
        csv_name = "labels.csv" if _record["dataset"] else "telemetry.csv"
        csv_file = (session_dir / csv_name).open("w", newline="")
        _record["csv_file"] = csv_file
        _record["csv_writer"] = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
        _record["csv_writer"].writeheader()
        csv_file.flush()
    if _record["video"]:
        path = str(session_dir / "validation_overlay.avi")
        for codec in ("XVID", "MJPG"):
            try:
                writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*codec),
                                         _record["video_fps"], frame_size)
                if writer.isOpened():
                    _record["video_writer"] = writer
                    return
                writer.release()
            except cv2.error:
                continue
        if _record["csv_writer"] is None:
            raise RuntimeError("Không mở được VideoWriter: " + path)
        _record["video"] = False
        _record["video_warning"] = "Không mở được video, tiếp tục ghi CSV"


def _record_worker(record_queue, stop_event, frame_size):
    try:
        _open_record_files(frame_size)
        while not stop_event.is_set() or not record_queue.empty():
            try:
                packet = record_queue.get(timeout=0.10)
            except queue.Empty:
                continue
            try:
                _write_record_packet(packet)
            finally:
                record_queue.task_done()
    except Exception as error:
        _record["worker_error"] = str(error)
        _record["active"] = False
        record_status.value = "Lỗi ghi dữ liệu: {}".format(error)
        btn_record_start.disabled = False
        btn_record_stop.disabled = True
    finally:
        _close_record_files()


def _stop_recording_internal(reason="Đã dừng record"):
    record_thread = None
    with _state_lock:
        record_thread = _record.get("thread")
        if not _record["active"] and record_thread is None:
            return
        _record["active"] = False
        stop_event = _record.get("stop_event")
        if stop_event is not None:
            stop_event.set()
        session_dir = _record["session_dir"]
    if (
        record_thread is not None
        and record_thread is not threading.current_thread()
    ):
        record_thread.join(timeout=5.0)
    with _state_lock:
        if record_thread is not None and record_thread.is_alive():
            record_status.value = (
                "<b>⏳ Đang hoàn tất record nền…</b> — {}".format(reason)
            )
            return
        _close_record_files()
        count = int(_record["written_count"])
        dropped = int(_record["dropped_frames"])
        worker_error = _record.get("worker_error") or _record.get("video_warning") or ""
        _record["thread"] = None
        _record["queue"] = None
        _record["stop_event"] = None
        btn_record_start.disabled = False
        btn_record_stop.disabled = True
        record_status.value = (
            "<b>⏹ Đã dừng record</b> — {} mẫu, bỏ {} — {}".format(
                count, dropped, reason
            )
        )
        if worker_error:
            record_status.value += " — lỗi: {}".format(worker_error)
        _log("{}; {} mẫu; bỏ {}; {}".format(
            reason, count, dropped, session_dir
        ))


def _start_recording_impl(button=None):
    with _state_lock:
        old_thread = _record.get("thread")
        if _record["active"] or (
            old_thread is not None and old_thread.is_alive()
        ):
            _log("Record đang hoạt động")
            return
        save_dataset = bool(record_dataset.value)
        save_video = bool(record_video.value)
        save_log = bool(record_log.value)
        if not (save_dataset or save_video or save_log):
            _log("Hãy chọn ít nhất một loại dữ liệu cần ghi")
            return
        if save_dataset and _state["mode"] != MODE_MANUAL:
            record_status.value = (
                "<b style='color:red'>❌ Dataset chỉ được ghi ở MANUAL.</b> "
                "AUTO chỉ được ghi video/log đánh giá."
            )
            _log("Từ chối ghi dataset vì mode không phải MANUAL")
            return
        if save_dataset and not _state["gamepad_connected"]:
            record_status.value = (
                "<b style='color:red'>❌ Chưa kích hoạt tay cầm.</b> "
                "Không thể tạo nhãn lái tay đáng tin cậy."
            )
            _log("Từ chối ghi dataset vì tay cầm chưa kết nối")
            return
        frame = getattr(camera, "value", None)
        if frame is None:
            _log("Camera chưa có frame; chưa thể record")
            return

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        if save_dataset:
            session_dir = DATASET_ROOT / ("session_" + stamp)
        else:
            session_dir = RECORDS_ROOT / ("run_" + stamp)
        images_dir = session_dir / "images" if save_dataset else None
        frame_height, frame_width = frame.shape[:2]
        requested_fps = float(record_fps.value)
        fps = requested_fps
        if _state["mode"] == MODE_AUTO:
            observed_fps = float(_state.get("control_fps") or 0.0)
            if observed_fps <= 0.0:
                # Control FPS is reset on AUTO entry, before automatic recording.
                observed_fps = 8.0 if _assist_factory is not None else 3.0
            fps = min(requested_fps, max(1.0, observed_fps))
        record_start_time = time.monotonic()
        record_queue = queue.Queue(maxsize=8)
        record_stop_event = threading.Event()
        record_thread = threading.Thread(
            target=_record_worker,
            args=(record_queue, record_stop_event, (int(frame_width), int(frame_height))),
            name="jetracer-recorder",
            daemon=True,
        )
        _record.update({
            "active": True, "dataset": save_dataset, "video": save_video,
            "save_stop_frame": save_video,
            "log": save_log, "session_dir": session_dir,
            "images_dir": images_dir, "csv_file": None,
            "csv_writer": None, "video_writer": None, "video_warning": "",
            "video_frame_index": 0, "video_fps": fps,
            "sample_index": 0, "written_count": 0,
            "start_time": record_start_time,
            "next_sample_time": record_start_time,
            "interval": 1.0 / max(fps, 1.0), "mode": _state["mode"],
            "queue": record_queue, "thread": record_thread,
            "stop_event": record_stop_event, "dropped_frames": 0,
            "worker_error": "",
        })
        btn_record_start.disabled = True
        btn_record_stop.disabled = False
        record_status.value = (
            "<b style='color:red'>🔴 ĐANG RECORD</b> — {} — {:.1f} FPS".format(
                _state["mode"], fps
            )
        )
        _log("Bắt đầu record: {}".format(session_dir))
        record_thread.start()


def _start_recording(button=None):
    try:
        _start_recording_impl(button)
    except Exception as error:
        _record["active"] = False
        _close_record_files()
        btn_record_start.disabled = False
        btn_record_stop.disabled = True
        record_status.value = (
            "<b style='color:red'>❌ Không thể bắt đầu record:</b> {}"
            .format(error)
        )
        _log("Lỗi bắt đầu record: {}".format(error))


def _record_frame_if_due(
    raw_frame, display_frame, frame_id, frame_time,
    frame_timestamp, control_applied_time, expected_generation=None,
):
    """Queue one matched camera/control/video sample without blocking AUTO."""
    with _state_lock:
        if expected_generation is not None and expected_generation != _model_generation:
            return
        if not _record["active"]:
            return
        if frame_time + 1e-9 < float(_record["next_sample_time"]):
            return

        interval = float(_record["interval"])
        next_sample_time = float(_record["next_sample_time"])
        while next_sample_time <= frame_time:
            next_sample_time += interval
        _record["next_sample_time"] = next_sample_time

        sample_index = int(_record["sample_index"])
        packet = {
            "sample_index": sample_index,
            "frame_id": int(frame_id),
            "frame_time": float(frame_time),
            "timestamp": frame_timestamp,
            "control_applied_time": float(control_applied_time),
            "raw_frame": raw_frame.copy() if _record["dataset"] else None,
            "display_frame": (
                display_frame.copy() if _record["video"] else None
            ),
            "telemetry": dict(_state.get("telemetry") or {}),
            "steering": float(car.steering),
            "throttle": float(car.throttle),
            "steering_gain": float(car.steering_gain),
            "throttle_gain": float(car.throttle_gain),
            "control_mode": _state["mode"],
            "dropped_frames": int(_record["dropped_frames"]),
        }
        record_queue = _record.get("queue")
        if record_queue is None:
            return
        try:
            record_queue.put_nowait(packet)
        except queue.Full:
            # Discard the oldest queued sample so saved video stays near live
            # time.  The dropped counter is written into subsequent log rows.
            try:
                record_queue.get_nowait()
                record_queue.task_done()
                _record["dropped_frames"] += 1
            except queue.Empty:
                pass
            packet["dropped_frames"] = int(_record["dropped_frames"])
            record_queue.put_nowait(packet)
        _record["sample_index"] = sample_index + 1
        if sample_index % max(1, int(_record["video_fps"] / 2)) == 0:
            record_status.value = (
                "<b style='color:red'>🔴 ĐANG RECORD</b> — hàng đợi {} — "
                "bỏ {} frame {}".format(
                    record_queue.qsize(), _record["dropped_frames"], _record["video_warning"]
                )
            )


def _stop_recording(button=None):
    _stop_recording_internal("Người dùng dừng")


def _save_snapshot(button=None):
    frame = _state.get("last_raw_frame")
    if frame is None:
        _log("Chưa có frame camera để lưu")
        return
    path = SNAPSHOTS_ROOT / "snapshot_{}.jpg".format(
        datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    )
    saved = cv2.imwrite(
        str(path), frame,
        [int(cv2.IMWRITE_JPEG_QUALITY), DATASET_JPEG_QUALITY],
    )
    if saved:
        _log("Đã lưu frame raw: {}".format(path))
    else:
        _log("Không lưu được frame: {}".format(path))


def _write_camera_json(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(".{}-{}.tmp".format(path.name, uuid4().hex))
    try:
        temporary.write_text(json.dumps(content, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()


def _camera_operation(action):
    global _camera_setup_busy
    with _state_lock:
        if not _can_use_camera_alignment():
            return
        frame = _state["last_raw_frame"]
        if frame is None:
            camera_alignment_status.value = "Đang chờ khung hình camera."
            return
        frame = frame.copy()
        _camera_setup_busy = True
        _sync_benchmark_controls()
    try:
        action(frame)
    except (ValueError, OSError, cv2.error) as error:
        camera_alignment_status.value = "Lỗi camera: {}".format(error)
    finally:
        with _state_lock:
            _camera_setup_busy = False
            _sync_benchmark_controls()


def _capture_camera_sample(frame):
    global _camera_sample_size
    image_size = tuple(frame.shape[1::-1])
    if _camera_samples and _camera_sample_size != image_size:
        raise ValueError("Độ phân giải đã đổi. Hãy xóa mẫu và lấy lại.")
    corners = _camera_alignment_module.find_corners(frame)
    if any(np.sqrt(np.mean((corners - previous) ** 2)) < 4.0 for previous in _camera_samples):
        raise ValueError("Mẫu quá giống ảnh trước. Di chuyển và nghiêng bảng rồi lấy lại.")
    _camera_samples.append(corners)
    _camera_sample_size = image_size
    camera_alignment_status.value = "Đã lấy {} mẫu; cần ít nhất {} mẫu khác góc.".format(
        len(_camera_samples), _camera_alignment_module.MIN_CALIBRATION_SAMPLES,
    )


def _reset_camera_samples(frame):
    _camera_samples.clear()
    camera_alignment_status.value = "Đã xóa mẫu đang thu. Có thể lấy lại từ đầu."


def _calibrate_camera(frame):
    global _camera_calibration, _camera_measurement
    if not _camera_samples:
        raise ValueError("Chưa lấy mẫu bảng caro.")
    calibration = _camera_alignment_module.calibrate(
        _camera_samples, _camera_sample_size, camera_square_mm.value,
    )
    saved = {"calibration_id": uuid4().hex, "created_utc": datetime.now(timezone.utc).isoformat(),
             "calibration": calibration}
    _write_camera_json(_camera_intrinsics_path, saved)
    _camera_calibration = saved
    _camera_measurement = None
    _camera_samples.clear()
    camera_alignment_status.value = (
        "Đã hiệu chuẩn, sai số chiếu lại {:.2f} px. Đặt bảng phẳng rồi bấm Đo góc camera."
        .format(calibration["reprojection_error_px"])
    )


def _measure_camera_pose(frame):
    global _camera_measurement
    if _camera_calibration is None:
        raise ValueError("Hãy hiệu chuẩn trước khi đo góc.")
    _camera_measurement = None
    calibration = _camera_calibration["calibration"]
    measurement = _camera_alignment_module.measure(frame, calibration)
    stamp = datetime.now(timezone.utc)
    snapshot = _camera_alignment_root / "angle_{}.jpg".format(stamp.strftime("%Y%m%d_%H%M%S_%f"))
    if not cv2.imwrite(str(snapshot), frame):
        raise OSError("Không lưu được ảnh đo góc.")
    measurement.update(calibration_id=_camera_calibration["calibration_id"],
                       measured_utc=stamp.isoformat(), image_size=calibration["image_size"],
                       snapshot=snapshot.relative_to(RECORDS_ROOT).as_posix())
    _write_camera_json(snapshot.with_suffix(".json"), measurement)
    _camera_measurement = measurement
    camera_alignment_status.value = "Chúc {:+.2f}° · Nghiêng {:+.2f}° · Sai số {:.2f} px".format(
        measurement["pitch_deg"], measurement["roll_deg"], measurement["reprojection_error_px"],
    )


# ------------------------------------------------------------
# Mode state machine
# ------------------------------------------------------------
def _confirm_rear(change):
    with _state_lock:
        ready = change["new"] and not rear_clear.disabled and _state["mode"] == MODE_STOP
        _state["backup_confirmed"] = time.monotonic() if ready else None
        btn_backup.disabled = not ready
        if ready:
            backup_status.value = "Bấm Lùi 1 nhịp trong 3 giây nếu phía sau vẫn trống."


def _backup_check(now):
    confirmed = _state["backup_confirmed"]
    last = _state["camera_stamp"]
    if (_state["mode"] != MODE_STOP or _state["shutdown"] or not AUTO_AVAILABLE
            or _assist_factory is None or _benchmark_run or _benchmark_pending
            or _record["active"] or _camera_setup_busy or _watchdog_stop.is_set()
            or not _watchdog_thread.is_alive()):
        return "Cần STOP, nạp đúng model xe 5 và kết thúc ghi hình."
    if not rear_clear.value or confirmed is None or not 0 <= now-confirmed <= 3.:
        return "Kiểm tra lại phía sau và tích xác nhận mới."
    if now-_state["neutral_since"] < .65 or car.throttle != 0.:
        return "Chờ xe dừng hẳn rồi xác nhận lại."
    if last is None or not 0 <= now-last < BACKUP_GAP:
        return "Camera chưa có hình mới."
    if not .10 <= float(auto_max_throttle.value) <= .12 or not 0 < float(car.throttle_gain) <= 1.:
        return "Đặt Auto max trong khoảng 0.10–0.12 và kiểm tra throttle gain."
    return ""


def _backup_stop_reason(now):
    if now >= _state["backup_deadline"]:
        return "Đã kết thúc nhịp lùi"
    if now-_state["last_command_time"] >= BACKUP_GAP:
        return "Dừng lùi vì mất hình"
    if not .10 <= float(auto_max_throttle.value) <= .12:
        return "Dừng lùi vì thay đổi ga"
    return ""


def _set_mode(new_mode, reason="", expected_generation=None, require_stale_command=False):
    global _lane_assist
    global _model_generation, _benchmark_run, _benchmark_pending, _armed_on_car_trial
    if new_mode not in (MODE_STOP, MODE_MANUAL, MODE_AUTO, MODE_BACKUP):
        raise ValueError("Mode không hợp lệ: {}".format(new_mode))
    with _state_lock:
        if _camera_setup_busy and new_mode != MODE_STOP:
            _log("Đang xử lý bảng caro. Chờ kết quả trước khi chạy xe.")
            return False
        if expected_generation is not None and expected_generation != _model_generation:
            return False
        if require_stale_command and (
            _state["mode"] != MODE_AUTO
            or time.monotonic() - _state["last_command_time"] <= MAX_COMMAND_GAP_SECONDS
        ):
            return False
        previous_mode = _state["mode"]
        now = time.monotonic()
        if new_mode != MODE_STOP and _state["shutdown"]:
            return False
        if previous_mode == MODE_BACKUP and new_mode != MODE_STOP:
            new_mode, reason = MODE_STOP, "Đã hủy nhịp lùi"
        if new_mode != MODE_STOP and now < _state["backup_lockout"]:
            return False
        if new_mode == MODE_BACKUP:
            issue = _backup_check(now)
            if issue:
                rear_clear.value = False
                backup_status.value = issue
                return False
        if new_mode == MODE_AUTO and not AUTO_AVAILABLE:
            new_mode = MODE_STOP
            reason = "AUTO chưa sẵn sàng; dùng MANUAL để thu dataset"
        if (new_mode == MODE_AUTO and follow_signs_toggle.value
                and (_assist_factory is None or not lane_assist_toggle.value)):
            new_mode = MODE_STOP
            reason = "Cần bật hỗ trợ bám làn xe 5 để đi theo biển"
        _model_generation += 1
        transition_generation = _model_generation
        _state["mode"] = MODE_STOP
        _set_car(0.0, 0.0, reassert_neutral=True)
        rear_clear.value = False
        _state["backup_confirmed"] = None
        _state["backup_deadline"] = None
        _state["rescan_until"] = 0.
        _state["neutral_since"] = time.monotonic()
        if previous_mode == MODE_BACKUP:
            _state["backup_lockout"] = _state["neutral_since"] + .65
            _state["rescan_until"] = _state["neutral_since"] + 5.
            backup_status.value = "Xe về STOP. Kiểm tra vị trí và ảnh mới trước khi bấm AUTO."
        elif new_mode == MODE_STOP and "opposite_lane" in reason:
            backup_status.value = "Vạch vàng nằm bên phải xe. Đặt lại xe giữa làn phải trước khi AUTO."
        elif new_mode == MODE_STOP and any(word in reason for word in (
                "corner_lost", "corner_blocked", "corner_tight", "sign_post_ahead",
                "corner_unverified", "perimeter_unverified", "junction_unverified")):
            backup_status.value = "Thiếu khoảng trống hoặc mất góc đảo. Kiểm tra xe và phía sau trước khi lùi."
        else:
            backup_status.value = ""
        _lane_assist = (_assist_factory(follow_signs=follow_signs_toggle.value) if new_mode == MODE_AUTO
                        and _assist_factory is not None and lane_assist_toggle.value else None)
        _state["mode"] = new_mode
        _sync_record_mode(new_mode)
        _state["last_command_time"] = time.monotonic()
        if new_mode == MODE_BACKUP:
            _state["backup_deadline"] = _state["last_command_time"] + BACKUP_DURATION
        if drive_controller is not None:
            drive_controller.reset(initial_throttle=0.0)
        _state["instability_count"] = 0
        _state["stability_count"] = 0
        _state["safety_stop"] = False
        _state["last_control_time"] = None
        _state["control_fps"] = 0.0
        _state["policy_previous_raw"] = None
        _state["policy_applied_steering"] = 0.0
        _state["policy_applied_throttle"] = 0.0
        _state["on_car_trace"].clear()
        if new_mode != MODE_AUTO or previous_mode != MODE_STOP:
            _armed_on_car_trial = None
        run = _benchmark_run
        _benchmark_run = None
        _benchmark_pending = None
        _sync_benchmark_controls()
    if run is not None and previous_mode == MODE_AUTO and (new_mode == MODE_MANUAL or reason == "intervention"):
        try:
            run.event("intervention", source="manual_mode" if new_mode == MODE_MANUAL else "operator_button")
        except Exception as error:
            _log("Không ghi được sự kiện can thiệp: {}".format(error))
    if run is not None:
        _finish_benchmark(reason or "mode_change", run=run)
    if _record["active"] and new_mode != previous_mode:
        _stop_recording_internal("Tự dừng khi chuyển mode")
    if transition_generation != _model_generation:
        return False
    if new_mode == MODE_MANUAL:
        if _state["gamepad_connected"]:
            _apply_manual_axes()
            extra = "tay cầm đang điều khiển"
        else:
            extra = "hãy kích hoạt tay cầm"
    elif new_mode in (MODE_AUTO, MODE_BACKUP):
        with _state_lock:
            if transition_generation != _model_generation:
                return False
            if (_assist_factory is not None and auto_record_toggle.value
                    and not _record["active"]):
                _start_recording()
        if new_mode == MODE_BACKUP:
            extra = "Lùi thẳng một nhịp · STOP để hủy"
        elif float(auto_max_throttle.value) <= 0.0:
            extra = "đang đứng yên; tăng Auto max throttle để chạy"
        else:
            extra = "model ONNX điều khiển góc lái và tốc độ"
        if _assist_factory is not None and new_mode == MODE_AUTO:
            extra += " · V10 " + ("BẬT" if _lane_assist is not None else "TẮT")
            extra += (" · THEO BIỂN ≤ 0.12" if _lane_assist is not None and _lane_assist.signs
                      else " · Theo biển TẮT")
    else:
        extra = reason or "xe đã dừng"
    _update_mode_status(extra)
    _log("Chuyển mode: {}{}".format(
        new_mode, " — " + reason if reason else ""
    ))
    return True


def _on_stop(button=None):
    _set_mode(MODE_STOP, "DỪNG KHẨN CẤP")


def _on_manual(button=None):
    _set_mode(MODE_MANUAL)


def _on_auto(button=None):
    _set_mode(MODE_AUTO)


def _watchdog_worker(stop_event):
    while not stop_event.wait(.02):
        with _state_lock:
            if stop_event is not _watchdog_stop:
                return
            now = time.monotonic()
            backup_stop = (_backup_stop_reason(now) if _state["mode"] == MODE_BACKUP else "")
            confirmed = _state["backup_confirmed"]
            if confirmed is not None and now-confirmed > 3.:
                rear_clear.value = False
                backup_status.value = "Xác nhận đã hết hạn. Kiểm tra lại phía sau."
            expired = (
                not _state["shutdown"] and _state["mode"] == MODE_AUTO
                and time.monotonic() - _state["last_command_time"] > MAX_COMMAND_GAP_SECONDS
            )
            generation = _model_generation
        if backup_stop:
            _set_mode(MODE_STOP, backup_stop, expected_generation=generation)
        elif expired:
            _set_mode(MODE_STOP, "watchdog_no_fresh_command",
                      expected_generation=generation, require_stale_command=True)


# ------------------------------------------------------------
# Camera callback: the only automatic writer to the vehicle.
# ------------------------------------------------------------
def _draw_common_overlay(frame, mode, steering, throttle):
    output = frame.copy()
    mode_color = (
        (0, 0, 255) if mode == MODE_STOP
        else (255, 180, 0) if mode == MODE_MANUAL
        else (0, 255, 0)
    )
    cv2.putText(
        output, "{} | {} | {}".format(mode, LIVE_BUILD, datetime.now().strftime("%H:%M:%S")), (8, 20),
        cv2.FONT_HERSHEY_SIMPLEX, 0.50, mode_color, 1,
    )
    cv2.putText(
        output, "MODEL: {}".format(
            backend.manifest["model_id"] if backend is not None else "MANUAL COLLECTION"
        ), (8, output.shape[0] - 8),
        cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 255, 255), 1,
    )
    cv2.putText(
        output, "Steer {:+.3f}  Thr {:+.3f}".format(steering, throttle),
        (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1,
    )
    if _record["active"]:
        cv2.circle(output, (output.shape[1] - 16, 14), 6, (0, 0, 255), -1)
    return output


def _on_camera_frame(change):
    if _state["shutdown"]:
        return
    raw_frame = change.get("new")
    if raw_frame is None:
        return
    frame_now = time.monotonic()
    raw_frame = raw_frame.copy()
    _state["last_raw_frame"] = raw_frame
    with _state_lock:
        _state["camera_stamp"] = frame_now
        mode = _state["mode"]
        active_backend = backend
        lane_assist = _lane_assist
        generation = _model_generation
    frame_timestamp = datetime.now().isoformat(timespec="milliseconds")
    _state["frame_sequence"] += 1
    frame_id = int(_state["frame_sequence"])
    previous_control_time = _state["last_control_time"]
    if previous_control_time is None:
        control_dt = 1.0 / 30.0
    else:
        control_dt = max(1.0 / 120.0, frame_now - previous_control_time)
        instantaneous_fps = 1.0 / control_dt
        if _state["control_fps"] <= 0.0:
            _state["control_fps"] = instantaneous_fps
        else:
            _state["control_fps"] = (
                0.80 * _state["control_fps"] + 0.20 * instantaneous_fps
            )
    _state["last_control_time"] = frame_now
    control_fps = float(_state["control_fps"])
    telemetry = {
        "raw_model_steering": None,
        "filtered_model_steering": None,
        "model_instability": 0.0,
        "curve_demand": None, "target_throttle": None,
        "control_fps": control_fps,
        "safety_stop": False,
    }

    try:
        if mode == MODE_AUTO:
            prediction = active_backend.predict(raw_frame)
            raw_steering = float(prediction["steering"])
            if not np.isfinite(raw_steering):
                raise RuntimeError("Model trả góc lái không hữu hạn")
            cue = lane_assist.observe(raw_frame, frame_now) if lane_assist is not None else None
            signs = lane_assist.signs if lane_assist is not None else None
            # Model work is outside the lock so STOP can invalidate it immediately.
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_AUTO:
                    return
                stop_reason = lane_assist.stop_reason if lane_assist is not None else ""
                evidence_dir = (_record["session_dir"] if stop_reason and _record["active"]
                                and _record["mode"] == MODE_AUTO and _record["save_stop_frame"] else None)
            # Stop the motor before draining the recorder or writing evidence.
            if stop_reason:
                stopped = _set_mode(MODE_STOP, "V10 " + stop_reason + " · kiểm tra xe trước khi chạy lại",
                                    expected_generation=generation)
                if stopped and evidence_dir is not None:
                    try:
                        path = evidence_dir / ("stop_{}_{}.jpg".format(stop_reason, frame_id))
                        if not cv2.imwrite(str(path), raw_frame):
                            _log("Không lưu được ảnh lúc dừng")
                    except (cv2.error, OSError) as error:
                        _log("Không lưu được ảnh lúc dừng " + str(error))
                return
            if time.monotonic() - frame_now > MAX_COMMAND_GAP_SECONDS:
                _set_mode(MODE_STOP, "inference_timeout", expected_generation=generation)
                return
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_AUTO:
                    return
                max_throttle = float(auto_max_throttle.value)
                if signs is not None:
                    max_throttle = min(max_throttle, .12)
                min_throttle = min(float(auto_min_throttle.value), max_throttle)
                drive_controller.set_throttle_limits(min_throttle, max_throttle)
                previous_raw = _state["policy_previous_raw"]
                previous_steering = _state["policy_applied_steering"]
                previous_throttle = _state["policy_applied_throttle"]
                policy_mode = _effective_throttle_policy_mode(active_backend)
                policy_status = "off"
                policy_recommendation = None
                policy_risk = 0.0
                if policy_mode != "off":
                    if max_throttle <= 0.0:
                        policy_status = "zero_throttle_warmup"
                    elif not _dashboard_throttle_policy.supports_limits(min_throttle, max_throttle):
                        policy_status = "unsupported_limits"
                        _update_throttle_policy_status(active_backend, "giới hạn ga không khớp policy")
                        if policy_mode == "active":
                            raise RuntimeError("RL active: giới hạn ga không khớp throttle policy; xe STOP")
                    else:
                        policy_recommendation = _dashboard_throttle_policy.recommend(
                            raw_steering, previous_raw, previous_steering, previous_throttle,
                            control_dt, min_throttle, max_throttle,
                        )
                        if policy_recommendation is None:
                            policy_status = "unsupported_state"
                        else:
                            if isinstance(policy_recommendation, (bool, np.bool_)):
                                raise ValueError("Throttle policy risk phải là số hữu hạn trong [0,1]")
                            policy_recommendation = float(policy_recommendation)
                            if not np.isfinite(policy_recommendation) or not 0.0 <= policy_recommendation <= 1.0:
                                raise ValueError("Throttle policy risk phải là số hữu hạn trong [0,1]")
                            policy_status = "supported"
                            if policy_mode == "active":
                                policy_risk = policy_recommendation
                active_run = _benchmark_run
                trial = active_run.metadata["settings"].get("on_car_learning") if active_run is not None else None
                profile = trial["profile"] if trial is not None else None
                trace = _state["on_car_trace"]
                if (profile not in (None, "baseline") and policy_mode == "active" and policy_status == "supported"
                        and control_fps >= LOW_CONTROL_FPS and not _state["safety_stop"]):
                    trace.append((frame_now, raw_steering))
                    trace[:] = [item for item in trace if item[0] >= frame_now - 0.55]
                    policy_risk = _dashboard_adjust_trial(profile, policy_risk, trace, min_throttle, max_throttle)
                else:
                    trace.clear()
                controller_options = {"external_risk": policy_risk} if policy_mode == "active" else {}
                if cue is not None:
                    controller_options["steering_assist"] = lane_assist
                    controller_options["external_risk"] = max(controller_options.get("external_risk", 0.), cue.risk)
                    if signs is not None:
                        controller_options["external_risk"] = max(controller_options["external_risk"], signs.risk)
                command = drive_controller.update(
                    raw_steering,
                    dt=control_dt,
                    **controller_options
                )
                low_control_fps = (
                    control_fps > 0.0 and control_fps < LOW_CONTROL_FPS
                )
                if command.instability >= MODEL_INSTABILITY_STOP:
                    _state["instability_count"] += 1
                    _state["stability_count"] = 0
                elif command.instability <= MODEL_INSTABILITY_RESUME:
                    _state["instability_count"] = max(
                        0, _state["instability_count"] - 2
                    )
                    _state["stability_count"] += 1
                else:
                    _state["instability_count"] = max(
                        0, _state["instability_count"] - 1
                    )
                    _state["stability_count"] = 0
                if (
                    not _state["safety_stop"]
                    and _state["instability_count"]
                    >= MODEL_INSTABILITY_STOP_FRAMES
                ):
                    _state["safety_stop"] = True
                elif (
                    _state["safety_stop"]
                    and _state["stability_count"]
                    >= MODEL_INSTABILITY_RESUME_FRAMES
                ):
                    _state["safety_stop"] = False
                    _state["instability_count"] = 0
                edge_hold = lane_assist is not None and lane_assist.hold_start
                safety_stop = bool(_state["safety_stop"]) or edge_hold
                if safety_stop:
                    applied_throttle = 0.0
                    steering_request = 0.0
                else:
                    applied_throttle = command.throttle
                    steering_request = command.steering
                    if low_control_fps:
                        applied_throttle = min(applied_throttle, min_throttle)

                with _state_lock:
                    if generation != _model_generation or _state["mode"] != MODE_AUTO:
                        return
                    steering, throttle = _set_car(steering_request, applied_throttle)
                    control_applied_time = time.monotonic()
                    _state["last_command_time"] = control_applied_time
                    _state["policy_previous_raw"] = raw_steering
                    _state["policy_applied_steering"] = steering
                    _state["policy_applied_throttle"] = throttle
            display_frame = _draw_common_overlay(
                raw_frame, mode, steering, throttle
            )
            if cue is not None:
                cv2.putText(display_frame, "JET5 V10 | {} {} {:.0%}".format(
                    "preview" if lane_assist.preview_active else "near", cue.source, cue.risk),
                    (8, 113), cv2.FONT_HERSHEY_SIMPLEX,
                    .40, (0, 205, 255), 1, cv2.LINE_AA)
            corner = signs.visible_corner if signs else None
            if signs is not None:
                sign_text = "SIGN {} {}  yaw {:+.0f}".format(
                    signs.direction.upper() or "-", signs.stage, signs.yaw)
                if signs.entry:
                    sign_text += " " + signs.entry
                if signs.wait_disk_until is not None:
                    sign_text += " WAIT SIGN"
                if signs.border_across:
                    sign_text += " BORDER"
                if signs.straight_hold:
                    sign_text += " STRAIGHT HOLD"
                if corner:
                    sign_text += " Y{}".format(corner[1])
                    cv2.circle(display_frame, corner, 7, (0, 230, 255), 2)
                cv2.putText(display_frame, sign_text, (8, 136), cv2.FONT_HERSHEY_SIMPLEX,
                            .50, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(
                display_frame,
                "Model {:+.2f}  Applied {:+.2f}  FPS {:.1f}".format(
                    raw_steering, steering, control_fps,
                ),
                (8, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1,
            )
            cv2.putText(
                display_frame,
                "Curve {:.2f}  Unstable {:.2f}  Target thr {:.2f}".format(
                    command.curve_demand, command.instability,
                    command.target_throttle,
                ),
                (8, 74), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 0), 1,
            )
            if safety_stop:
                cv2.putText(
                    display_frame, ("V10 CHECKING EDGE" if edge_hold else
                                    "MODEL UNSTABLE - THROTTLE STOPPED"), (8, 94),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, (0, 0, 255), 1,
                )
            elif low_control_fps:
                cv2.putText(
                    display_frame, "LOW CONTROL FPS - SPEED LIMITED", (8, 94),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 165, 255), 1,
                )
            perimeter = lane_assist.perimeter if lane_assist else None
            left_border = lane_assist.left_border if lane_assist else None
            measured_road = perimeter or left_border
            policy_telemetry = {
                "lane_assist": cue is not None,
                "edge_source": cue.source if cue is not None else "",
                "edge_risk": cue.risk if cue is not None else None,
                "edge_preview": lane_assist.preview_active if lane_assist else "",
                "shoulder_x46": perimeter.shoulder_x if perimeter else None,
                "divider_x46": measured_road.divider_x if measured_road else None,
                "left_border_x46": left_border.x if left_border else None,
                "waiting_for_sign": signs.wait_disk_until is not None if signs else "",
                "sign_stage": signs.stage if signs else "off",
                "sign_direction": signs.direction if signs else "",
                "sign_x": signs.panel.x if signs and signs.panel else "",
                "sign_height": signs.panel.h if signs and signs.panel else "",
                "sign_yaw_deg": signs.yaw if signs else None,
                "turn_request": signs.request if signs else None,
                "sign_age_ms": (1000.*(frame_now-signs.seen)
                                if signs and signs.seen is not None else None),
                "turn_entry": signs.entry if signs else "",
                "border_across_exit": signs.border_across if signs else "",
                "corner_x": corner[0] if corner else "",
                "corner_y": corner[1] if corner else "",
                "straight_hold": signs.straight_hold if signs else "",
                "raw_model_steering": raw_steering, "filtered_model_steering": command.steering,
                "target_throttle": command.target_throttle,
                "rl_mode": policy_mode, "rl_status": policy_status,
                "rl_risk_recommendation": policy_recommendation, "rl_risk_applied": policy_risk,
                "low_control_fps": low_control_fps,
                "previous_raw_model_steering": previous_raw,
                "previous_applied_steering": previous_steering,
                "previous_applied_throttle": previous_throttle, "control_dt": control_dt,
            }
            if profile is not None:
                policy_telemetry["on_car_profile"] = profile
            telemetry.update(policy_telemetry)
            telemetry.update({
                "model_instability": command.instability,
                "curve_demand": command.curve_demand,
                "target_throttle": command.target_throttle,
                "safety_stop": safety_stop,
                "model_id": active_backend.manifest["model_id"],
                "preprocess_ms": prediction.get("preprocess_ms", 0.0),
                "inference_ms": prediction.get("inference_ms", 0.0),
                "postprocess_ms": prediction.get("postprocess_ms", 0.0),
                "total_ms": prediction.get("total_ms", 0.0),
            })
            with _state_lock:
                run = _benchmark_run if generation == _model_generation else None
            if run is not None:
                telemetry["benchmark_run_id"] = run.run_id
                try:
                    frame_metrics = {
                        "frame_id": frame_id, "steering": steering, "throttle": throttle,
                        "preprocess_ms": prediction.get("preprocess_ms", 0.0),
                        "inference_ms": prediction.get("inference_ms", 0.0),
                        "postprocess_ms": prediction.get("postprocess_ms", 0.0),
                        "total_ms": prediction.get("total_ms", 0.0),
                        "callback_to_command_ms": 1000.0 * (control_applied_time - frame_now),
                        "safety_stop": safety_stop,
                    }
                    frame_metrics.update(policy_telemetry)
                    run.record_frame(frame_metrics)
                except RuntimeError:
                    # A concurrent STOP may have detached/finalized this run.
                    if run is _benchmark_run:
                        raise
        elif mode == MODE_BACKUP:
            # Only a new camera callback can apply negative throttle. Never
            # restart a pulse after a deadline, mode change or stalled frame.
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_BACKUP:
                    return
                now = time.monotonic()
                issue = _backup_stop_reason(now)
                if now-frame_now >= BACKUP_GAP or raw_frame.shape[:2] != (360, 640):
                    issue = "Dừng lùi vì ảnh trễ hoặc sai kích thước"
                if not issue:
                    steering, throttle = _set_car(0., -.10)
                    control_applied_time = time.monotonic()
                    _state["last_command_time"] = control_applied_time
            if issue:
                _set_mode(MODE_STOP, issue, expected_generation=generation)
                return
            telemetry.update({"target_throttle": throttle, "sign_stage": "backup",
                              "model_id": active_backend.manifest["model_id"]})
            display_frame = _draw_common_overlay(raw_frame, mode, steering, throttle)
        elif mode == MODE_MANUAL:
            steering = float(car.steering)
            throttle = float(car.throttle)
            control_applied_time = time.monotonic()
            display_frame = _draw_common_overlay(
                raw_frame, mode, steering, throttle
            )
        else:
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_STOP:
                    return
                steering, throttle = _set_car(0.0, 0.0)
            control_applied_time = time.monotonic()
            display_frame = _draw_common_overlay(
                raw_frame, mode, steering, throttle
            )

        telemetry["steering"] = steering
        telemetry["throttle"] = throttle
        with _state_lock:
            if generation != _model_generation or mode != _state["mode"]:
                return
            _state["telemetry"] = telemetry
            _state["last_display_frame"] = display_frame

        try:
            _record_frame_if_due(
                raw_frame, display_frame, frame_id, frame_now,
                frame_timestamp, control_applied_time,
                expected_generation=generation,
            )
        except Exception as record_error:
            _stop_recording_internal("Lỗi recorder: {}".format(record_error))

        now = time.monotonic()
        if now - _state["last_preview_time"] >= 1.0 / PREVIEW_FPS:
            if mode == MODE_STOP and now < _state["rescan_until"]:
                # The old turn is gone. Report only what the new view shows.
                from runtime.jet5_signs import stopped_view
                names = stopped_view(raw_frame)
                with _state_lock:
                    if generation == _model_generation and not rear_clear.value:
                        backup_status.value = "STOP · Ảnh mới sau lùi · " + names
            _update_yolo_preview(raw_frame, frame_id, frame_now, frame_timestamp)
            if mode == MODE_AUTO:
                _update_throttle_policy_status(active_backend, policy_status,
                                               policy_recommendation, policy_risk)
            success, jpeg = cv2.imencode(
                ".jpg", display_frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), PREVIEW_JPEG_QUALITY],
            )
            if success:
                camera_view.value = jpeg.tobytes()
                _state["last_preview_time"] = now
            motor_value = throttle * float(car.throttle_gain)
            instability_text = (
                _fmt(telemetry.get("model_instability"), 2) or "--"
            )
            telemetry_status.value = (
                "<b>Steering:</b> {:+.3f} &nbsp; "
                "<b>Throttle:</b> {:+.3f} &nbsp; "
                "<b>Motor:</b> {:+.3f} &nbsp; "
                "<b>Model unstable:</b> {} &nbsp; <b>FPS:</b> {:.1f}".format(
                    steering, throttle, motor_value,
                    instability_text,
                    control_fps,
                )
            )
            active_run = _benchmark_run
            if _dashboard_live_summary and active_run is not None and now - _state["last_benchmark_preview"] >= 1.0:
                live = active_run.live_summary()
                inference_p95 = live["timings_ms"]["inference_ms"]["p95"]
                callback_p95 = live["timings_ms"]["callback_to_command_ms"]["p95"]
                benchmark_status.value = (
                    "<b>{}</b> | {} frame | {:.1f}s | window {} frame | "
                    "FPS {} | inference p95 {} ms | callback→command p95 {} ms"
                    .format(live["run_id"], live["frame_count"], live["duration_s"],
                            live["window_size"], _fmt(live["effective_fps"], 1),
                            _fmt(inference_p95, 2), _fmt(callback_p95, 2))
                )
                _state["last_benchmark_preview"] = now
    except Exception as error:
        if not _set_mode(MODE_STOP, "inference_error", expected_generation=generation):
            return
        _update_mode_status("Lỗi inference; xe đã dừng")
        camera_status.value = (
            "<b style='color:red'>❌ Lỗi camera/inference:</b> {}".format(error)
        )
        _log("Lỗi callback: {}".format(error))
        with event_output:
            traceback.print_exc()


# ------------------------------------------------------------
# Shutdown and callbacks
# ------------------------------------------------------------
def shutdown_dashboard(button=None, release_camera=True):
    _set_mode(MODE_STOP, "shutdown")
    yolo_toggle.value = False
    yolo_toggle.disabled = True
    _watchdog_stop.set()
    watchdog_thread = globals().get("_watchdog_thread")
    if watchdog_thread is not None and watchdog_thread is not threading.current_thread():
        watchdog_thread.join(timeout=0.5)
    _stop_recording_internal("Dashboard shutdown")
    _state["mode"] = MODE_STOP
    _state["shutdown"] = True
    _sync_benchmark_controls()
    _set_car(0.0, 0.0)
    if drive_controller is not None:
        drive_controller.reset(initial_throttle=0.0)
    _unbind_gamepad()
    try:
        camera.unobserve(_on_camera_frame, names="value")
    except Exception:
        pass
    try:
        camera.running = False
    except Exception:
        pass
    if release_camera:
        try:
            camera.cap.release()
        except Exception:
            pass
    for button_widget in (
        btn_stop, btn_manual, btn_auto, btn_backup, btn_record_start, btn_record_stop,
        btn_snapshot, btn_gamepad_connect, btn_shutdown,
        btn_load_model, btn_benchmark_start, btn_benchmark_finish,
        btn_benchmark_lap, btn_benchmark_sector, btn_benchmark_contact, btn_benchmark_intervention,
        btn_prepare_trial,
    ):
        button_widget.disabled = True
    _update_mode_status("dashboard đã tắt")


btn_gamepad_connect.on_click(_connect_gamepad)
btn_load_model.on_click(_load_selected_model)
btn_benchmark_start.on_click(_start_benchmark)
btn_benchmark_finish.on_click(lambda button: _set_mode(MODE_STOP, "completed"))
btn_benchmark_lap.on_click(lambda button: _benchmark_event("lap"))
btn_benchmark_sector.on_click(lambda button: _benchmark_event("sector"))
btn_benchmark_contact.on_click(lambda button: _benchmark_event("line_contact"))
btn_benchmark_intervention.on_click(lambda button: _benchmark_event("intervention"))
btn_prepare_trial.on_click(_prepare_on_car_trial)
gamepad.observe(_on_gamepad_connection, names="connected")
manual_max_throttle.observe(_apply_manual_axes, names="value")
manual_steering_scale.observe(_apply_manual_axes, names="value")
steering_rate_selector.observe(_on_steering_rate_change, names="value")
btn_apply_shadow_floor.on_click(_apply_shadow_floor)
btn_camera_sample.on_click(lambda button: _camera_operation(_capture_camera_sample))
btn_camera_calibrate.on_click(lambda button: _camera_operation(_calibrate_camera))
btn_camera_reset_samples.on_click(lambda button: _camera_operation(_reset_camera_samples))
btn_camera_measure.on_click(lambda button: _camera_operation(_measure_camera_pose))
btn_stop.on_click(_on_stop)
btn_manual.on_click(_on_manual)
btn_auto.on_click(_on_auto)
rear_clear.observe(_confirm_rear, names="value")
btn_backup.on_click(lambda button: _set_mode(MODE_BACKUP))
btn_record_start.on_click(_start_recording)
btn_record_stop.on_click(_stop_recording)
btn_snapshot.on_click(_save_snapshot)
btn_shutdown.on_click(shutdown_dashboard)


# ------------------------------------------------------------
# Final dashboard layout: this is the only display cell.
# ------------------------------------------------------------
manual_panel = widgets.VBox([
    widgets.HTML(
        "<h3>🎮 Điều khiển tay cầm</h3>"
        "<p>Hiển thị tay cầm, xoay hai cần, bấm <b>Kích hoạt</b>, "
        "sau đó chọn <b>MANUAL</b>.</p>"
    ),
    gamepad, gamepad_status, btn_gamepad_connect,
    manual_max_throttle, manual_steering_scale,
])
auto_panel = widgets.VBox([
    model_selector, btn_load_model, model_status, throttle_policy_status,
    widgets.HTML(
        "<h3>🤖 Tự lái</h3>"
        + (
            "<p>Đang ở chế độ thu dataset: AUTO đã khóa. "
            "Dùng MANUAL và tab Record để ghi dữ liệu.</p>"
            if COLLECTION_ONLY else
            "<p>Chọn và nạp model góc lái hoặc segmentation + geometry. "
            "Tất cả dùng adaptive throttle chung; nạp model đặt max throttle = 0.</p>"
        )
    ),
    auto_max_throttle, auto_min_throttle, steering_rate_selector,
    lane_assist_toggle, follow_signs_toggle, auto_record_toggle,
    widgets.HTML("<b>Lấy lại tầm nhìn khi STOP</b> · Camera trước không thấy phía sau. "
                 "Mỗi lần xác nhận chỉ cho lùi thẳng một nhịp, ga −0.10 trong khoảng 0.45 giây. "
                 "Xe dừng lại và chờ bạn bấm AUTO."),
    widgets.HBox([rear_clear, btn_backup]), backup_status,
    widgets.HBox([shadow_floor_preset, btn_apply_shadow_floor]),
    widgets.HTML(
        "<p>Đi theo biển dùng camera trực tiếp. YOLO nền chỉ ghi log và hiển thị. "
        "V10 đánh dấu góc đảo đang theo dõi bằng vòng tròn vàng. "
        "Xe dừng hẳn sau 4 khung liên tiếp xác nhận dải đỏ hoặc đảo gạch chéo. "
        "Khi model dao động mạnh {} frame, xe tạm cắt ga và "
        "tự chạy lại sau {} frame ổn định; "
        "control dưới {:.0f} FPS sẽ khóa ga ở mức tối thiểu.</p>".format(
            MODEL_INSTABILITY_STOP_FRAMES,
            MODEL_INSTABILITY_RESUME_FRAMES,
            LOW_CONTROL_FPS,
        )
    ),
])
benchmark_panel = widgets.VBox([
    widgets.HTML(
        "<h3>Benchmark theo từng lượt chạy</h3>"
        "<p>Nạp model, chọn AUTO, đặt ga rồi bắt đầu tại vạch xuất phát. "
        "Mỗi lượt chỉ dùng một model. Dừng xe khi kết thúc.</p>"
        "<p>Để thu log cho RL, dùng PilotNet với RL active và bật ô ghi quan sát. "
        "Bấm Chạm vạch một lần khi bắt đầu chạm, đánh dấu hết mỗi vòng và bấm Kết thúc + STOP để lưu lượt. "
        "Trainer trên PC dùng log sau lượt để tạo policy thử nghiệm.</p>"
        "<p>Latency là thời gian từ callback camera đến lệnh motor; "
        "không phải sensor-to-actuator. Chạm vạch và thời gian vòng cần người đánh dấu.</p>"
    ),
    benchmark_track, benchmark_observed,
    widgets.HBox([btn_benchmark_start, btn_benchmark_finish]),
    widgets.HBox([btn_benchmark_lap, btn_benchmark_sector, btn_benchmark_contact]),
    btn_benchmark_intervention, benchmark_status,
] + ([btn_prepare_trial, on_car_status] if _dashboard_learner is not None else []))
record_panel = widgets.VBox([
    widgets.HTML(
        "<h3>💾 Record</h3>"
        "<p><b>Dataset</b> lưu frame raw + labels.csv và chỉ hoạt động ở "
        "MANUAL. AUTO dùng video/log để validation.</p>"
    ),
    record_dataset, record_video, record_log, record_fps,
    widgets.HBox([btn_record_start, btn_record_stop, btn_snapshot]),
    record_status,
])
safety_panel = widgets.VBox([
    widgets.HTML(
        "<h3>🛡️ An toàn và phiên làm việc</h3>"
        "<p>Dừng khẩn cấp chỉ đưa xe về STOP. Nút tắt dashboard còn "
        "gỡ callback và giải phóng camera để notebook khác có thể dùng.</p>"
    ),
    btn_shutdown,
    widgets.HTML(
        "<p><b>Dataset:</b> {}</p><p><b>Records:</b> {}</p>".format(
            DATASET_ROOT, RECORDS_ROOT
        )
    ),
])

camera_alignment_panel = widgets.VBox([
    widgets.HTML(
        "<h3>Góc camera</h3>"
        "<p>Khi xe STOP, lấy ít nhất 8 mẫu bảng caro 9 × 6 giao điểm trong. "
        "Di chuyển bảng qua các vùng ảnh, đổi khoảng cách và độ nghiêng giữa các mẫu.</p>"
        "<p>Sau khi hiệu chuẩn, đặt bảng phẳng trên sa bàn trước xe để đo góc chúc và nghiêng. "
        "Đo lại sau mỗi lần chỉnh gá camera.</p>"
    ),
    camera_square_mm,
    widgets.HBox([btn_camera_sample, btn_camera_calibrate, btn_camera_reset_samples]),
    btn_camera_measure, camera_alignment_status,
])
tabs = widgets.Tab(children=[manual_panel, auto_panel, record_panel, benchmark_panel,
                            safety_panel, camera_alignment_panel])
tabs.set_title(0, "Manual")
tabs.set_title(1, "Auto")
tabs.set_title(2, "Record")
tabs.set_title(3, "Benchmark")
tabs.set_title(4, "Safety")
tabs.set_title(5, "Góc camera")

camera_panel = widgets.VBox([
    widgets.HTML("<h3>📷 Camera live</h3>"),
    camera_view, camera_status, telemetry_status,
    yolo_toggle, yolo_status, yolo_view,
])
dashboard = widgets.VBox([
    widgets.HTML(
        "<h2>JetRacer Live Control Center</h2>"
        "<p><b>{}</b> — {}.</p>"
        .format(
            LIVE_BUILD,
            "thu dataset bằng tay cầm; AUTO đã khóa"
            if COLLECTION_ONLY else "chọn model trong tab Auto; so sánh ở cell cuối",
        )
    ),
    mode_status,
    widgets.HBox([btn_stop, btn_manual, btn_auto]),
    widgets.HBox([camera_panel, tabs]),
    widgets.HTML("<h3>📋 Event log</h3>"),
    event_output,
])

_state["shutdown"] = False
_update_throttle_policy_status(backend)
_set_mode(MODE_STOP, "khởi động an toàn")
_refresh_models()
_watchdog_thread = threading.Thread(target=_watchdog_worker, args=(_watchdog_stop,), daemon=True)
_watchdog_thread.start()
camera.observe(_on_camera_frame, names="value")
camera.running = True
camera_status.value = (
    "<b style='color:green'>📷 Camera đang hoạt động</b> — "
    "preview khoảng {} FPS".format(int(PREVIEW_FPS))
)
display(dashboard)
_log("Dashboard đã sẵn sàng; xe đang STOP")
'''


COMPARISON = r'''# ============================================================
# 5. COMPARE COMPLETED RUNS (RERUN AFTER 1, 2 OR 3 MODELS)
# ============================================================
# This cell can also run after Restart Kernel without initializing the car.
from pathlib import Path

comparison_root = Path.cwd() / "records" / "benchmarks"
try:
    from runtime.comparison import display_comparison
except ImportError as error:
    print("Upload runtime/ để xem biểu đồ so sánh: {}".format(error))
else:
    display_comparison(comparison_root)
'''


def main():
    notebook = {"nbformat": 4, "nbformat_minor": 4, "cells": []}
    for index, source in enumerate((INTRO, SETUP, HARDWARE, MODEL, DASHBOARD, COMPARISON)):
        cell = {"cell_type": "markdown" if index == 0 else "code",
                "metadata": {}, "source": source.splitlines(keepends=True)}
        if index:
            cell.update(execution_count=None, outputs=[])
        notebook["cells"].append(cell)
    notebook["metadata"] = {
        "kernelspec": {
            "display_name": "Python 3",
            "language": "python",
            "name": "python3",
        },
        "language_info": {"name": "python", "version": "3.6"},
    }
    OUTPUT_PATH.write_text(json.dumps(notebook, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print("Generated {}".format(OUTPUT_PATH))


if __name__ == "__main__":
    main()
