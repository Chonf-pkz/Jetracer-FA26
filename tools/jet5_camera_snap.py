"""Take one still and note the camera settings of a car. Runs on the car, no motor.

    python3 jet5_camera_snap.py xe5                    # on jetracer-5
    python3 jet5_camera_snap.py xemoi --like cam_xe5   # on the other car

--like opens the camera with the pipeline noted on jetracer-5, as the notebook
will. Nothing on the car is changed; the result is the folder cam_<name>.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np


SIZE = (640, 360)
WARM_S, FRAMES, STILL = 2.5, 20, 3.0


def sha(path):
    try:
        return hashlib.sha256(Path(str(path)).read_bytes()).hexdigest()
    except (IOError, OSError) as error:
        return "không đọc được: {}".format(error)


def text(path):
    try:
        return Path(path).read_bytes().replace(b"\0", b"").decode("utf-8", "ignore").strip()
    except (IOError, OSError):
        return ""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name")
    parser.add_argument("--like", help="thư mục cam_... đã chụp trên xe 5")
    args = parser.parse_args()
    out = Path("cam_"+args.name)
    if out.exists():
        sys.exit("Đã có {}. Đổi tên lượt chụp.".format(out))
    pinned = json.loads((Path(args.like)/"meta.json").read_text(encoding="utf-8"))["pipeline"] if args.like else None

    from jetcam import csi_camera
    own = []

    class Camera(csi_camera.CSICamera):
        def _gst_str(self, *a, **k):
            own.append(super()._gst_str(*a, **k))
            return pinned or own[-1]

    try:
        camera = Camera(width=SIZE[0], height=SIZE[1], capture_width=1280, capture_height=720, capture_fps=30)
    except RuntimeError as error:
        sys.exit("Không mở được camera ({}). Tắt mọi kernel notebook và ROS rồi thử lại.".format(error))
    if not own:
        sys.exit("jetcam trên xe này không dùng _gst_str; gửi file {} cho Claude.".format(csi_camera.__file__))
    try:
        end = time.time()+WARM_S                # Exposure and white balance settle.
        while time.time() < end:
            camera.cap.read()
        frames = []
        for _ in range(FRAMES):
            ok, frame = camera.cap.read()
            if not ok or frame.shape != (SIZE[1], SIZE[0], 3):
                sys.exit("Camera trả khung hình lỗi")
            frames.append(frame)
    finally:
        camera.cap.release()
    frames = np.asarray(frames, np.float32)
    moved = float(np.abs(frames[0]-frames[-1]).mean())
    if moved > STILL:
        sys.exit("Cảnh hoặc xe đang chuyển động ({:.1f}). Giữ yên rồi chụp lại.".format(moved))

    meta = {
        "schema": 1, "name": args.name, "size": list(SIZE),
        "serial": text("/proc/device-tree/serial-number"), "hostname": text("/etc/hostname"),
        "l4t": text("/etc/nv_tegra_release").split("\n")[0],
        "pipeline": pinned or own[-1], "own_pipeline": own[-1],
        "jetcam_file": csi_camera.__file__, "jetcam_source": text(csi_camera.__file__),
        "isp_files": {str(p): sha(p) for p in sorted(Path("/var/nvidia/nvcam/settings").glob("*"))
                      if p.is_file()},
        "motion": round(moved, 2),
    }
    if not meta["serial"]:
        sys.exit("Không đọc được số seri của Jetson")
    out.mkdir()
    cv2.imwrite(str(out/"frame.png"), np.rint(frames.mean(0)).astype(np.uint8))
    (out/"meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    print("Đã lưu", out, "| xe", meta["hostname"], "| seri", meta["serial"])
    print("Pipeline:", meta["pipeline"])
    print("File ISP:", ", ".join(meta["isp_files"]) or "không có")


if __name__ == "__main__":
    main()
