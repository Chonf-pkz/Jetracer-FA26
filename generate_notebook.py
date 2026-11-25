"""Generate the Speedtrack collection, inference, benchmark and comparison notebook."""

from pathlib import Path

import json


OUTPUT_PATH = Path(__file__).resolve().parent / "live_inference.ipynb"


INTRO = r'''# JetRacer Live Control Center

Notebook hợp nhất điều khiển tay cầm, tự lái, camera và recorder.

Mặc định `COLLECTION_ONLY = True`: chỉ cần notebook và thư viện phần cứng để
thu dataset với driver phần cứng sẵn có, chưa cần `runtime/`, PyTorch,
ONNX Runtime hoặc model.
Chạy đầy đủ các mục setup **1–3** để khởi tạo phần cứng và thư mục lưu dữ liệu.
Mục **4** hiển thị dashboard tương tác; mục **5** cuối notebook so sánh kết quả.
Sau khi export, upload `runtime/` và `models/`, đặt `COLLECTION_ONLY = False`,
rồi chọn model và bấm **Nạp model** trong dashboard. Mọi lần nạp đều đưa xe về STOP.
Tab **Benchmark** ghi một lượt chạy cho model hiện tại: bắt đầu ở vạch xuất phát,
đánh dấu vòng/chạm vạch/can thiệp bằng nút. Chỉ bật xác nhận quan sát khi có người
ghi đầy đủ các sự kiện; thiếu quan sát sẽ được hiển thị là chưa biết, không phải 0.
**Cell cuối** đọc kết quả đã lưu để chọn và so sánh 1–3 lượt chạy, chạy lại tùy ý.
Tab **Góc lái** đo lại góc bánh thật theo lệnh lái để đổi sai số model sang độ.
Khi record dataset, nút **Chạm vạch/Hết vòng** (hoặc Y/X trên tay cầm) đánh flag
để training loại frame không sạch.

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

COLLECTION_ONLY = True  # Thu dataset trước; chỉ đổi False khi đã có model mới.
LIVE_BUILD = "SPEEDTRACK_BENCHMARK_V1"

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
print("Chế độ:", "THU DATASET / MANUAL" if COLLECTION_ONLY else "MODEL ONLY (không geometry)")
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
car.steering = 0.0
car.throttle_gain = INITIAL_THROTTLE_GAIN
car.steering_gain = INITIAL_STEERING_GAIN

try:
    car.steering_motor.set_pulse_width_range(500, 2500)
    print("✅ PWM lái: 500–2500 µs")
except Exception as error:
    print("⚠️ Không thể đặt PWM lái:", error)

camera = CSICamera(
    width=CAMERA_WIDTH,
    height=CAMERA_HEIGHT,
    capture_width=1280,
    capture_height=720,
    capture_fps=30,
)
camera.running = False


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
MODEL_ROOT = PROJECT_ROOT / "models"
backend = None
drive_controller = None
registry = None
BenchmarkRun = None
if not COLLECTION_ONLY:
    from runtime.registry import ModelRegistry
    from runtime.controller import AdaptiveDriveController
    from runtime.benchmark import BenchmarkRun

    registry = ModelRegistry(MODEL_ROOT)

    drive_controller = AdaptiveDriveController(
        min_throttle=0.0,
        max_throttle=0.0,
        max_steering=0.85,
        steering_gain=1.10,
        steering_exponent=0.88,
        dead_zone=0.04,
        anticipation_gain=0.30,
        curve_full_scale=0.65,
        straight_time_constant=0.14,
        corner_time_constant=0.07,
        steering_rate_limit=2.40,
        acceleration_rate=0.18,
        deceleration_rate=1.20,
        instability_weight=0.40,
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
AUTO_AVAILABLE = not COLLECTION_ONLY and backend is not None and drive_controller is not None
_model_generation = globals().get("_model_generation", 0)
_benchmark_run = None
_benchmark_pending = None
_benchmark_last_summary = None
_watchdog_stop = threading.Event()

PREVIEW_FPS = 12.0
PREVIEW_JPEG_QUALITY = 65
DATASET_JPEG_QUALITY = 90
CALIBRATION_PATH = PROJECT_ROOT / "calibration" / "steering.json"
steering_calibration = None
try:
    import runtime.steering_calibration as steering_calibration
except ImportError:
    pass  # COLLECTION_ONLY có thể chưa upload runtime/; dùng góc mặc định.
STEERING_MAX_DEG = (
    steering_calibration.load_max_deg(CALIBRATION_PATH)
    if steering_calibration is not None else 30.0
)
FLAG_HOLD_SECONDS = 1.0   # frame sau khi bấm flag cũng mang nhãn flag
FLAG_MIN_INTERVAL = 0.30  # chống bấm đúp
GAMEPAD_FLAG_BUTTON = 3   # Y: chạm vạch
GAMEPAD_LAP_BUTTON = 2    # X: hết vòng
MODEL_INSTABILITY_STOP = 0.95
MODEL_INSTABILITY_STOP_FRAMES = 8
MODEL_INSTABILITY_RESUME = 0.60
MODEL_INSTABILITY_RESUME_FRAMES = 10
LOW_CONTROL_FPS = 5.0
MAX_COMMAND_GAP_SECONDS = 0.5

_state_lock = threading.RLock()
_state = {
    "mode": MODE_STOP,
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
    "calibration_steering": None,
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
    "flags_file": None,
    "flags_writer": None,
    "lap_index": 0,
    "flag_count": 0,
    "flag_kind": "",
    "flag_until": 0.0,
    "last_flag_time": 0.0,
}

_gamepad_observers = []
_calibration_points = []


# ------------------------------------------------------------
# Widgets
# ------------------------------------------------------------
camera_view = widgets.Image(
    format="jpeg", width=CAMERA_WIDTH, height=CAMERA_HEIGHT
)
mode_status = widgets.HTML()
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
benchmark_track = widgets.Text(value="speedtrack", description="Track")
benchmark_lap_length = widgets.BoundedFloatText(
    value=0.0, min=0.0, max=1000.0, step=0.1, description="Dài vòng (m)",
    layout=widgets.Layout(width="260px"),
)
benchmark_observed = widgets.Checkbox(
    value=False, description="Có người ghi đầy đủ vòng/chạm vạch/can thiệp",
    indent=False,
)
btn_benchmark_start = widgets.Button(description="Bắt đầu lượt chạy", button_style="success")
btn_benchmark_finish = widgets.Button(description="Kết thúc + STOP")
btn_benchmark_lap = widgets.Button(description="Qua vạch / hết vòng")
btn_benchmark_contact = widgets.Button(description="Chạm vạch", button_style="warning")
btn_benchmark_intervention = widgets.Button(description="Can thiệp + STOP", button_style="danger")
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
record_dataset = widgets.Checkbox(
    value=True, description="Dataset raw + labels.csv (chỉ MANUAL)", indent=False
)
record_video = widgets.Checkbox(
    value=False, description="Video overlay", indent=False
)
record_log = widgets.Checkbox(
    value=True, description="Telemetry CSV", indent=False
)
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
btn_flag_contact = widgets.Button(
    description="🚩 Chạm vạch (Y)", button_style="warning", disabled=True,
    layout=widgets.Layout(width="190px", height="42px"),
)
btn_flag_bad = widgets.Button(
    description="⚠️ Frame xấu", disabled=True,
    layout=widgets.Layout(width="150px", height="42px"),
)
btn_flag_lap = widgets.Button(
    description="🏁 Hết vòng (X)", button_style="info", disabled=True,
    layout=widgets.Layout(width="170px", height="42px"),
)
flag_status = widgets.HTML(
    value="<b>🚩 Flag:</b> bấm khi đang record; frame quanh lúc chạm sẽ bị loại khi train"
)
calibration_level = widgets.Dropdown(
    options=[("-1.0", -1.0), ("-0.5", -0.5), ("0.0 (giữa)", 0.0), ("+0.5", 0.5), ("+1.0", 1.0)],
    value=0.0, description="Lệnh lái",
    layout=widgets.Layout(width="260px"),
)
btn_cal_apply = widgets.Button(
    description="Đặt lái (xe đứng yên)", layout=widgets.Layout(width="210px"),
)
calibration_measured = widgets.BoundedFloatText(
    value=0.0, min=-60.0, max=60.0, step=0.5, description="Góc đo (độ)",
    layout=widgets.Layout(width="260px"),
)
btn_cal_add = widgets.Button(description="Ghi điểm", button_style="success")
btn_cal_fit = widgets.Button(description="Tính + lưu", button_style="info")
btn_cal_clear = widgets.Button(description="Xoá điểm")
calibration_status = widgets.HTML(
    value="<b>Góc lái:</b> đang dùng ±{:.1f}° ở lệnh ±1.0".format(STEERING_MAX_DEG)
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


def _sync_benchmark_controls():
    busy = _benchmark_run is not None or _benchmark_pending is not None
    stopped = _state["shutdown"]
    auto_max_throttle.disabled = busy or stopped or not AUTO_AVAILABLE
    auto_min_throttle.disabled = busy or stopped or not AUTO_AVAILABLE
    benchmark_track.disabled = busy or stopped
    benchmark_lap_length.disabled = busy or stopped
    benchmark_observed.disabled = busy or stopped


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
        _benchmark_last_summary = run.finish(reason=reason)
        if _benchmark_run is None and _benchmark_pending is None:
            benchmark_status.value = (
                "<b>Đã lưu:</b> {} — {}. Chạy cell cuối để so sánh."
                .format(run.run_id, reason)
            )
        _log("Benchmark đã lưu: {}".format(run.run_dir))
    except Exception as error:
        benchmark_status.value = "<b>Không hoàn tất file benchmark:</b> {}".format(error)
        _log("Benchmark chưa hoàn tất; giữ các file đã ghi để kiểm tra: {}".format(error))


def _load_selected_model(button=None):
    global backend, AUTO_AVAILABLE, _model_generation
    _set_mode(MODE_STOP, "model_change")
    with _state_lock:
        _model_generation += 1
        backend = None
        AUTO_AVAILABLE = False
        btn_auto.disabled = True
        auto_max_throttle.value = 0.0
        auto_max_throttle.disabled = True
        auto_min_throttle.disabled = True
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
            backend = candidate
            AUTO_AVAILABLE = True
            btn_auto.disabled = False
            auto_max_throttle.disabled = False
            auto_min_throttle.disabled = False
            model_status.value = "<b>Model:</b> {} — {}".format(
                candidate.manifest.get("display_name", candidate.manifest["model_id"]), ", ".join(candidate.providers)
            )
            _log("Đã nạp {}; xe vẫn STOP, Auto max throttle = 0".format(model_selector.value))
        except Exception as error:
            _set_car(0.0, 0.0)
            model_status.value = "<b>Nạp model thất bại; AUTO khóa:</b> {}".format(error)
            _log("Nạp model thất bại: {}".format(error))


def _start_benchmark(button=None):
    global _benchmark_run, _benchmark_pending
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
        min_limit = min(float(auto_min_throttle.value), max_limit)
        drive_controller.set_throttle_limits(min_limit, max_limit)
        settings = {
            "track_label": benchmark_track.value,
            "lap_length_m": (
                float(benchmark_lap_length.value)
                if float(benchmark_lap_length.value) > 0 else None
            ),
            "camera_width": CAMERA_WIDTH, "camera_height": CAMERA_HEIGHT,
            "min_throttle": min_limit,
            "max_throttle": max_limit,
            "steering_gain": float(car.steering_gain),
            "throttle_gain": float(car.throttle_gain),
            "steering_controller_gain": 1.10,
            "steering_rate_limit": 2.40,
            "controller": {
                key: value for key, value in vars(drive_controller).items()
                if not key.startswith("_") and isinstance(value, (str, int, float, bool))
            },
            "build": LIVE_BUILD,
        }
        observed = bool(benchmark_observed.value)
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
        benchmark_status.value = "<b>Đang đo:</b> {}".format(run.run_id)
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
        if run is None:
            _log("Chưa bắt đầu benchmark")
            return
    try:
        run.event(kind)
        _log("Đã ghi sự kiện: {}".format(kind))
    except RuntimeError:
        _log("Lượt benchmark vừa kết thúc; sự kiện không được thêm")


def _set_car(steering, throttle):
    steering = _clip(steering)
    throttle = _clip(throttle)
    with _state_lock:
        car.steering = steering
        car.throttle = throttle
    return steering, throttle


def _update_mode_status(extra=""):
    mode = _state["mode"]
    colors = {MODE_STOP: "red", MODE_MANUAL: "#0b70c9", MODE_AUTO: "green"}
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
    for button_index, kind in (
        (GAMEPAD_FLAG_BUTTON, "line_contact"), (GAMEPAD_LAP_BUTTON, "lap"),
    ):
        if len(gamepad.buttons) > button_index:
            callback = _on_gamepad_button(kind)
            gamepad.buttons[button_index].observe(callback, names="value")
            _gamepad_observers.append((gamepad.buttons[button_index], callback))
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
    "flag", "lap_index",
]
FLAG_FIELDS = ["sample_index", "elapsed_seconds", "kind", "lap_index"]


def _close_record_files():
    with _state_lock:
        flags_file = _record.get("flags_file")
        _record["flags_file"] = None
        _record["flags_writer"] = None
        if flags_file is not None:
            try:
                flags_file.flush()
                flags_file.close()
            except Exception:
                pass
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
        "flag": packet.get("flag", ""),
        "lap_index": int(packet.get("lap_index", 0)),
    }
    csv_writer = _record.get("csv_writer")
    if csv_writer is not None:
        csv_writer.writerow(row)
        _record["csv_file"].flush()
    _record["written_count"] = int(_record["written_count"]) + 1


def _record_worker(record_queue, stop_event):
    try:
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
        worker_error = _record.get("worker_error") or ""
        _record["thread"] = None
        _record["queue"] = None
        _record["stop_event"] = None
        btn_record_start.disabled = False
        btn_record_stop.disabled = True
        for flag_button in (btn_flag_contact, btn_flag_bad, btn_flag_lap):
            flag_button.disabled = True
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
        session_dir.mkdir(parents=True, exist_ok=False)

        images_dir = None
        if save_dataset:
            images_dir = session_dir / "images"
            images_dir.mkdir(parents=False, exist_ok=False)

        csv_file = None
        csv_writer = None
        if save_dataset or save_log:
            csv_name = "labels.csv" if save_dataset else "telemetry.csv"
            csv_file = (session_dir / csv_name).open("w", newline="")
            csv_writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            csv_writer.writeheader()
            csv_file.flush()

        video_writer = None
        requested_fps = float(record_fps.value)
        fps = requested_fps
        if _state["mode"] == MODE_AUTO:
            observed_fps = float(_state.get("control_fps") or 0.0)
            if observed_fps <= 0.0:
                observed_fps = 3.0
            fps = min(requested_fps, max(1.0, observed_fps))
        if save_video:
            video_path = session_dir / "validation_overlay.avi"
            fourcc = cv2.VideoWriter_fourcc(*"XVID")
            frame_height, frame_width = frame.shape[:2]
            video_writer = cv2.VideoWriter(
                str(video_path), fourcc, fps,
                (int(frame_width), int(frame_height))
            )
            if not video_writer.isOpened():
                if csv_file is not None:
                    csv_file.close()
                raise RuntimeError(
                    "Không mở được VideoWriter: {}".format(video_path)
                )

        flags_file = None
        flags_writer = None
        if save_dataset or save_log:
            flags_file = (session_dir / "flags.csv").open("w", newline="")
            flags_writer = csv.DictWriter(flags_file, fieldnames=FLAG_FIELDS)
            flags_writer.writeheader()
            flags_file.flush()

        record_start_time = time.monotonic()
        record_queue = queue.Queue(maxsize=8)
        record_stop_event = threading.Event()
        record_thread = threading.Thread(
            target=_record_worker,
            args=(record_queue, record_stop_event),
            name="jetracer-recorder",
            daemon=True,
        )
        _record.update({
            "active": True, "dataset": save_dataset, "video": save_video,
            "log": save_log, "session_dir": session_dir,
            "images_dir": images_dir, "csv_file": csv_file,
            "csv_writer": csv_writer, "video_writer": video_writer,
            "video_frame_index": 0, "video_fps": fps,
            "sample_index": 0, "written_count": 0,
            "start_time": record_start_time,
            "next_sample_time": record_start_time,
            "interval": 1.0 / max(fps, 1.0), "mode": _state["mode"],
            "queue": record_queue, "thread": record_thread,
            "stop_event": record_stop_event, "dropped_frames": 0,
            "worker_error": "",
            "flags_file": flags_file, "flags_writer": flags_writer,
            "lap_index": 0, "flag_count": 0, "flag_kind": "",
            "flag_until": 0.0, "last_flag_time": 0.0,
        })
        record_thread.start()
        btn_record_start.disabled = True
        btn_record_stop.disabled = False
        for flag_button in (btn_flag_contact, btn_flag_bad, btn_flag_lap):
            flag_button.disabled = flags_writer is None
        flag_status.value = "<b>🚩 Flag:</b> vòng 0 — 0 flag"
        record_status.value = (
            "<b style='color:red'>🔴 ĐANG RECORD</b> — {} — {:.1f} FPS".format(
                _state["mode"], fps
            )
        )
        _log("Bắt đầu record: {}".format(session_dir))


def _start_recording(button=None):
    try:
        _start_recording_impl(button)
    except Exception as error:
        _record["active"] = False
        _close_record_files()
        btn_record_start.disabled = False
        btn_record_stop.disabled = True
        for flag_button in (btn_flag_contact, btn_flag_bad, btn_flag_lap):
            flag_button.disabled = True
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
            "flag": (
                _record["flag_kind"] if frame_time < float(_record["flag_until"]) else ""
            ),
            "lap_index": int(_record["lap_index"]),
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
        record_status.value = (
            "<b style='color:red'>🔴 ĐANG RECORD</b> — hàng đợi {} — "
            "bỏ {} frame".format(
                record_queue.qsize(), _record["dropped_frames"]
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


# ------------------------------------------------------------
# Operator flags: đánh dấu chạm vạch / frame xấu / hết vòng khi thu dataset.
# Ghi vào flags.csv và cột flag/lap_index của labels.csv; training tự loại
# các frame quanh lúc chạm (xem training/data.py).
# ------------------------------------------------------------
def _refresh_flag_status():
    flag_status.value = "<b>🚩 Flag:</b> vòng {} — {} flag".format(
        int(_record["lap_index"]), int(_record["flag_count"])
    )


def _mark_record_event(kind):
    """Ghi một sự kiện người vận hành vào phiên record hiện tại."""
    if kind not in ("line_contact", "bad", "lap"):
        raise ValueError("Loại flag không hợp lệ: {}".format(kind))
    with _state_lock:
        writer = _record.get("flags_writer")
        if not _record["active"] or writer is None:
            _log("Chưa record dataset/log; flag không được ghi")
            return False
        now = time.monotonic()
        if now - float(_record["last_flag_time"]) < FLAG_MIN_INTERVAL:
            return False
        _record["last_flag_time"] = now
        if kind == "lap":
            _record["lap_index"] = int(_record["lap_index"]) + 1
        else:
            _record["flag_count"] = int(_record["flag_count"]) + 1
            _record["flag_kind"] = kind
            _record["flag_until"] = now + FLAG_HOLD_SECONDS
        try:
            writer.writerow({
                "sample_index": int(_record["sample_index"]),
                "elapsed_seconds": _fmt(now - float(_record["start_time"]), 6),
                "kind": kind,
                "lap_index": int(_record["lap_index"]),
            })
            _record["flags_file"].flush()
        except ValueError:
            return False  # file vừa bị đóng khi dừng record
        _refresh_flag_status()
    _log("Đã ghi: {} (vòng {})".format(kind, _record["lap_index"]))
    return True


def _on_gamepad_button(kind):
    def callback(change):
        if float(change.get("new") or 0.0) > 0.5:
            _mark_record_event(kind)
    return callback


# ------------------------------------------------------------
# Hiệu chỉnh góc lái: đặt lệnh, đo góc bánh thật, fit max_deg.
# ------------------------------------------------------------
def _calibration_apply(button=None):
    with _state_lock:
        if _state["mode"] != MODE_STOP or _record["active"]:
            calibration_status.value = (
                "<b style='color:red'>❌ Chỉ đặt lái khi STOP và không record.</b>"
            )
            return
        _state["calibration_steering"] = float(calibration_level.value)
        _set_car(float(calibration_level.value), 0.0)
    calibration_status.value = (
        "<b>Đã đặt lệnh {:+.2f}</b> (ga 0) — đo góc bánh rồi nhập 'Góc đo'. "
        "Góc dương = bánh quay cùng phía với lệnh dương.".format(
            float(calibration_level.value)
        )
    )


def _calibration_add(button=None):
    command = float(calibration_level.value)
    if _state["calibration_steering"] is None or abs(
        float(_state["calibration_steering"]) - command
    ) > 1e-9:
        calibration_status.value = (
            "<b style='color:red'>❌ Hãy bấm 'Đặt lái' đúng lệnh này trước khi ghi.</b>"
        )
        return
    _calibration_points[:] = [
        point for point in _calibration_points if abs(point[0] - command) > 1e-9
    ]
    _calibration_points.append((command, float(calibration_measured.value)))
    _calibration_points.sort()
    calibration_status.value = "<b>Điểm đã ghi:</b> " + ", ".join(
        "{:+.1f}→{:+.1f}°".format(c, d) for c, d in _calibration_points
    )


def _calibration_fit(button=None):
    global STEERING_MAX_DEG
    if steering_calibration is None:
        calibration_status.value = (
            "<b style='color:red'>❌ Upload thư mục runtime/ để tính hiệu chỉnh.</b>"
        )
        return
    try:
        result = steering_calibration.fit_steering_calibration(_calibration_points)
        steering_calibration.save_calibration(CALIBRATION_PATH, result)
    except (ValueError, OSError) as error:
        calibration_status.value = "<b style='color:red'>❌ {}</b>".format(error)
        return
    STEERING_MAX_DEG = float(result["max_deg"])
    calibration_status.value = (
        "<b style='color:green'>✅ Đã lưu</b> — hết cỡ ±{:.1f}°, lệch tâm {:+.1f}° "
        "(≈ lệnh {:+.3f}), sai số RMSE {:.2f}° — {}".format(
            result["max_deg"], result["center_offset_deg"],
            result["center_offset_command"], result["rmse_deg"], CALIBRATION_PATH,
        )
    )
    _log("Hiệu chỉnh góc lái: ±{:.1f}°".format(STEERING_MAX_DEG))


def _calibration_clear(button=None):
    del _calibration_points[:]
    calibration_status.value = "<b>Góc lái:</b> đã xoá điểm đo"


# ------------------------------------------------------------
# Mode state machine
# ------------------------------------------------------------
def _set_mode(new_mode, reason="", expected_generation=None, require_stale_command=False):
    global _model_generation, _benchmark_run, _benchmark_pending
    if new_mode not in (MODE_STOP, MODE_MANUAL, MODE_AUTO):
        raise ValueError("Mode không hợp lệ: {}".format(new_mode))
    with _state_lock:
        if expected_generation is not None and expected_generation != _model_generation:
            return False
        if require_stale_command and (
            _state["mode"] != MODE_AUTO
            or time.monotonic() - _state["last_command_time"] <= MAX_COMMAND_GAP_SECONDS
        ):
            return False
        previous_mode = _state["mode"]
        if new_mode == MODE_AUTO and not AUTO_AVAILABLE:
            new_mode = MODE_STOP
            reason = "AUTO chưa sẵn sàng; dùng MANUAL để thu dataset"
        _model_generation += 1
        transition_generation = _model_generation
        _state["mode"] = new_mode
        _state["calibration_steering"] = None
        _set_car(0.0, 0.0)
        _state["last_command_time"] = time.monotonic()
        if drive_controller is not None:
            drive_controller.reset(initial_throttle=0.0)
        _state["instability_count"] = 0
        _state["stability_count"] = 0
        _state["safety_stop"] = False
        _state["last_control_time"] = None
        _state["control_fps"] = 0.0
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
    elif new_mode == MODE_AUTO:
        if float(auto_max_throttle.value) <= 0.0:
            extra = "đang đứng yên; tăng Auto max throttle để chạy"
        else:
            extra = "model ONNX điều khiển góc lái và tốc độ"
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
    while not stop_event.wait(0.1):
        with _state_lock:
            if stop_event is not _watchdog_stop:
                return
            expired = (
                not _state["shutdown"] and _state["mode"] == MODE_AUTO
                and time.monotonic() - _state["last_command_time"] > MAX_COMMAND_GAP_SECONDS
            )
            generation = _model_generation
        if expired:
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
        output, "MODE: {}".format(mode), (8, 20),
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
        cv2.circle(output, (212, 12), 6, (0, 0, 255), -1)
    return output


def _on_camera_frame(change):
    if _state["shutdown"]:
        return
    raw_frame = change.get("new")
    if raw_frame is None:
        return
    raw_frame = raw_frame.copy()
    _state["last_raw_frame"] = raw_frame
    with _state_lock:
        mode = _state["mode"]
        active_backend = backend
        generation = _model_generation
    frame_now = time.monotonic()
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
            # Model work is outside the lock so STOP can invalidate it immediately.
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_AUTO:
                    return
                if time.monotonic() - frame_now > MAX_COMMAND_GAP_SECONDS:
                    _set_mode(MODE_STOP, "inference_timeout")
                    return
            with _state_lock:
                if generation != _model_generation or _state["mode"] != MODE_AUTO:
                    return
                max_throttle = float(auto_max_throttle.value)
                min_throttle = min(float(auto_min_throttle.value), max_throttle)
                drive_controller.set_throttle_limits(min_throttle, max_throttle)
                command = drive_controller.update(
                    raw_steering,
                    dt=control_dt,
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
                safety_stop = bool(_state["safety_stop"])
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
            display_frame = _draw_common_overlay(
                raw_frame, mode, steering, throttle
            )
            cv2.putText(
                display_frame,
                "Model {:+.2f}  Applied {:+.2f}  FPS {:.1f}".format(
                    raw_steering, command.steering, control_fps,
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
                    display_frame, "MODEL UNSTABLE - THROTTLE STOPPED", (8, 94),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, (0, 0, 255), 1,
                )
            elif low_control_fps:
                cv2.putText(
                    display_frame, "LOW CONTROL FPS - SPEED LIMITED", (8, 94),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 165, 255), 1,
                )
            telemetry.update({
                "raw_model_steering": raw_steering,
                "filtered_model_steering": command.steering,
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
                    run.record_frame({
                        "frame_id": frame_id, "steering": steering, "throttle": throttle,
                        "preprocess_ms": prediction.get("preprocess_ms", 0.0),
                        "inference_ms": prediction.get("inference_ms", 0.0),
                        "postprocess_ms": prediction.get("postprocess_ms", 0.0),
                        "total_ms": prediction.get("total_ms", 0.0),
                        "callback_to_command_ms": 1000.0 * (control_applied_time - frame_now),
                        "safety_stop": safety_stop,
                    })
                except RuntimeError:
                    # A concurrent STOP may have detached/finalized this run.
                    if run is _benchmark_run:
                        raise
        elif mode == MODE_MANUAL:
            steering = float(car.steering)
            throttle = float(car.throttle)
            control_applied_time = time.monotonic()
            display_frame = _draw_common_overlay(
                raw_frame, mode, steering, throttle
            )
        else:
            # STOP luôn ga 0; chỉ tab Góc lái được giữ lái đứng yên để đo.
            hold_steering = _state.get("calibration_steering")
            steering, throttle = _set_car(
                0.0 if hold_steering is None else hold_steering, 0.0
            )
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
            if active_run is not None and now - _state["last_benchmark_preview"] >= 1.0:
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
    _watchdog_stop.set()
    watchdog_thread = globals().get("_watchdog_thread")
    if watchdog_thread is not None and watchdog_thread is not threading.current_thread():
        watchdog_thread.join(timeout=0.5)
    _stop_recording_internal("Dashboard shutdown")
    _state["mode"] = MODE_STOP
    _state["shutdown"] = True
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
        btn_stop, btn_manual, btn_auto, btn_record_start, btn_record_stop,
        btn_snapshot, btn_gamepad_connect, btn_shutdown,
        btn_load_model, btn_benchmark_start, btn_benchmark_finish,
        btn_benchmark_lap, btn_benchmark_contact, btn_benchmark_intervention,
        btn_flag_contact, btn_flag_bad, btn_flag_lap,
        btn_cal_apply, btn_cal_add, btn_cal_fit, btn_cal_clear,
    ):
        button_widget.disabled = True
    _update_mode_status("dashboard đã tắt")


btn_gamepad_connect.on_click(_connect_gamepad)
btn_load_model.on_click(_load_selected_model)
btn_benchmark_start.on_click(_start_benchmark)
btn_benchmark_finish.on_click(lambda button: _set_mode(MODE_STOP, "completed"))
btn_benchmark_lap.on_click(lambda button: _benchmark_event("lap"))
btn_benchmark_contact.on_click(lambda button: _benchmark_event("line_contact"))
btn_benchmark_intervention.on_click(lambda button: _benchmark_event("intervention"))
gamepad.observe(_on_gamepad_connection, names="connected")
manual_max_throttle.observe(_apply_manual_axes, names="value")
manual_steering_scale.observe(_apply_manual_axes, names="value")
btn_stop.on_click(_on_stop)
btn_manual.on_click(_on_manual)
btn_auto.on_click(_on_auto)
btn_record_start.on_click(_start_recording)
btn_record_stop.on_click(_stop_recording)
btn_snapshot.on_click(_save_snapshot)
btn_flag_contact.on_click(lambda button: _mark_record_event("line_contact"))
btn_flag_bad.on_click(lambda button: _mark_record_event("bad"))
btn_flag_lap.on_click(lambda button: _mark_record_event("lap"))
btn_cal_apply.on_click(_calibration_apply)
btn_cal_add.on_click(_calibration_add)
btn_cal_fit.on_click(_calibration_fit)
btn_cal_clear.on_click(_calibration_clear)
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
    model_selector, btn_load_model, model_status,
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
    auto_max_throttle, auto_min_throttle,
    widgets.HTML(
        "<p><b>Safety:</b> chỉ cắt ga khi model dao động rất mạnh {} frame; "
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
        "<p>Latency là thời gian từ callback camera đến lệnh motor; "
        "không phải sensor-to-actuator. Chạm vạch và thời gian vòng cần người đánh dấu.</p>"
    ),
    benchmark_track, benchmark_lap_length, benchmark_observed,
    widgets.HTML(
        "<p>Nhập chiều dài một vòng (đo bằng thước dây theo đường xe chạy) để có "
        "tốc độ trung bình = chiều dài / thời gian vòng. Để 0 nếu không biết.</p>"
    ),
    widgets.HBox([btn_benchmark_start, btn_benchmark_finish]),
    widgets.HBox([btn_benchmark_lap, btn_benchmark_contact]),
    btn_benchmark_intervention, benchmark_status,
])
record_panel = widgets.VBox([
    widgets.HTML(
        "<h3>💾 Record</h3>"
        "<p><b>Dataset</b> lưu frame raw + labels.csv và chỉ hoạt động ở "
        "MANUAL. AUTO dùng video/log để validation.</p>"
    ),
    record_dataset, record_video, record_log, record_fps,
    widgets.HBox([btn_record_start, btn_record_stop, btn_snapshot]),
    record_status,
    widgets.HTML(
        "<h4>🚩 Thu dataset sạch</h4>"
        "<p>Chạy một vòng không chạm vạch. Người ngồi cạnh bấm <b>Chạm vạch</b> "
        "(hoặc nút Y trên tay cầm) ngay khi bánh chạm/đè vạch, <b>Hết vòng</b> (X) "
        "khi qua vạch xuất phát. Khi train, các frame từ 2 giây trước đến 1 giây "
        "sau mỗi flag tự bị loại; có thể loại cả vòng có flag.</p>"
    ),
    widgets.HBox([btn_flag_contact, btn_flag_bad, btn_flag_lap]),
    flag_status,
])
calibration_panel = widgets.VBox([
    widgets.HTML(
        "<h3>📐 Đo lại góc lái</h3>"
        "<p>Nhấc xe hoặc để xe đứng yên ở <b>STOP</b>. Chọn lệnh lái, bấm "
        "<b>Đặt lái</b>, đo góc bánh trước thực tế (thước đo góc hoặc app đo góc), "
        "nhập rồi bấm <b>Ghi điểm</b>. Đo ít nhất 3 điểm gồm cả hai phía "
        "(khuyến nghị −1, −0.5, 0, +0.5, +1). Sau đó bấm <b>Tính + lưu</b>.</p>"
        "<p>Kết quả lưu ở <code>calibration/steering.json</code> và dùng cho "
        "cột <code>steering_angle_est_deg</code> cùng báo cáo sai số theo độ "
        "(<code>--steering-max-deg</code> khi evaluate).</p>"
    ),
    calibration_level, btn_cal_apply, calibration_measured,
    widgets.HBox([btn_cal_add, btn_cal_fit, btn_cal_clear]),
    calibration_status,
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

tabs = widgets.Tab(children=[
    manual_panel, auto_panel, record_panel, benchmark_panel, calibration_panel, safety_panel,
])
tabs.set_title(0, "Manual")
tabs.set_title(1, "Auto")
tabs.set_title(2, "Record")
tabs.set_title(3, "Benchmark")
tabs.set_title(4, "Góc lái")
tabs.set_title(5, "Safety")

camera_panel = widgets.VBox([
    widgets.HTML("<h3>📷 Camera live</h3>"),
    camera_view, camera_status, telemetry_status,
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
