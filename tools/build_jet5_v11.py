"""Generate the V11 notebook and package from the frozen V10 package.

Nothing of V10 is written: the V10 notebook is read out of its zip, every
replacement must match exactly once, and an existing output is never
overwritten. Usage: python tools/build_jet5_v11.py [--package]
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


ROOT = Path(__file__).resolve().parents[1]
V10 = ROOT / ".local/live-inference-jet5-signs10.zip"
PACKAGE = ROOT / ".local/live-inference-jet5-signs11.zip"
NOTEBOOK = ROOT / "live_inference_v11.ipynb"
ADDED = ["runtime/jet5_lane_v11.py", "runtime/jet5_center_v11.py",
         "runtime/jet5_light_v11.py", "runtime/jet5_v11.json"]

EDITS = [
    # (text, replacement, expected count)
    ("LIVE_JET5_SIGNS_10", "LIVE_JET5_SIGNS_11", 2),
    ("V10 đối chiếu vạch vàng với lề đỏ trắng để chỉnh về làn phải (**yellow_drift**).",
     "V11 chạy giữa đường và khóa ga khi gặp đèn đỏ. Tham số nằm trong `runtime/jet5_v11.json`. "
     "**Bản này chưa thử trên xe**: đọc `docs/jet5-v11/README.md` trước khi chạy.", 1),
    ("from runtime.jet5_lane import Jet5LaneAssist, JET5_LANE_SHA256, ASSIST_VERSION",
     "from runtime.jet5_lane_v11 import (Jet5LaneAssistV11 as Jet5LaneAssist,\n"
     "                                                    JET5_LANE_SHA256, ASSIST_VERSION)", 1),
    ("if ASSIST_VERSION != 10:", "if ASSIST_VERSION != 11:", 1),
    ("trong live-v10.", "trong live-v11.", 1),
    ("Jet5 V10", "Jet5 V11", 1),
    ("V10 tắt", "V11 tắt", 1),
    ('" · V10 "', '" · V11 "', 1),
    ('"V10 " + stop_reason', '"V11 " + stop_reason', 1),
    ("JET5 V10 |", "JET5 V11 |", 1),
    ("V10 CHECKING EDGE", "V11 CHECKING EDGE", 1),
    ("V10 đánh dấu góc", "V11 đánh dấu góc", 1),
    # Record the exact configuration with a benchmark run.
    ('            "jet5_lane_assist": _lane_assist is not None,\n',
     '            "jet5_lane_assist": _lane_assist is not None,\n'
     '            "jet5_v11": dict(_lane_assist.cfg) if _lane_assist is not None else None,\n', 1),
    # Throttle lock, separate from steering and from the safety stop.
    ('''                    if low_control_fps:
                        applied_throttle = min(applied_throttle, min_throttle)
''', '''                    if low_control_fps or (lane_assist is not None and lane_assist.slow):
                        applied_throttle = min(applied_throttle, min_throttle)
                light_hold = lane_assist is not None and lane_assist.light_hold
                if light_hold:
                    applied_throttle = 0.0
                    # Restart from the lowest speed after a green.
                    drive_controller.reset(initial_throttle=0.0)
''', 1),
    ('''            corner = signs.visible_corner if signs else None
''', '''            if lane_assist is not None:
                cv2.putText(display_frame, "CENTER {} {:+.2f} x{:.0%} | LIGHT {} {}".format(
                    lane_assist.center.source, lane_assist.center.steering, lane_assist.center_weight,
                    lane_assist.light.color.upper() or "-", lane_assist.light.reason),
                    (8, 156), cv2.FONT_HERSHEY_SIMPLEX, .40,
                    (0, 0, 255) if light_hold else (0, 255, 0), 1, cv2.LINE_AA)
            corner = signs.visible_corner if signs else None
''', 1),
    ('''                "straight_hold": signs.straight_hold if signs else "",
''', '''                "straight_hold": signs.straight_hold if signs else "",
''' + '''                "center_enabled": lane_assist.cfg["center_enabled"] if lane_assist else "",
                "center_source": lane_assist.center.source if lane_assist else "",
                "center_x_m": (lane_assist.center.center.x if lane_assist
                               and lane_assist.center.center else None),
                "center_steering": lane_assist.center.steering if lane_assist else None,
                "center_weight": lane_assist.center_weight if lane_assist else None,
                "horizon_y": lane_assist.center.horizon if lane_assist else None,
                "light_enabled": lane_assist.cfg["light_enabled"] if lane_assist else "",
                "light_color": lane_assist.light.color if lane_assist else "",
                "light_px": (lane_assist.light.lamp.h if lane_assist
                             and lane_assist.light.lamp else ""),
                "light_state": lane_assist.light.state if lane_assist else "",
                "light_reason": lane_assist.light.reason if lane_assist else "",
                "light_hold": light_hold,
                "crosswalk_m": (lane_assist.light.zebra.distance if lane_assist
                                and lane_assist.light.zebra
                                and lane_assist.light.zebra_seen == frame_now else None),
''', 1),
    ('"border_across_exit", "corner_x", "corner_y", "straight_hold",\n',
     '"border_across_exit", "corner_x", "corner_y", "straight_hold",\n'
     '    "center_enabled", "center_source", "center_x_m", "center_steering", "center_weight",\n'
     '    "horizon_y", "light_enabled", "light_color", "light_px", "light_state", "light_reason",\n'
     '    "light_hold", "crosswalk_m",\n', 1),
    ('        "corner_y": telemetry.get("corner_y", ""),\n',
     '        "corner_y": telemetry.get("corner_y", ""),\n'
     + "".join('        "{0}": telemetry.get("{0}", ""),\n'.format(k) for k in (
         "center_enabled", "center_source", "light_enabled", "light_color", "light_px",
         "light_state", "light_reason", "light_hold"))
     + "".join('        "{0}": _fmt(telemetry.get("{0}"), 3),\n'.format(k) for k in (
         "center_x_m", "center_steering", "center_weight", "horizon_y", "crosswalk_m")), 1),
    ("(1000.*(frame_now-signs.seen)", "(1000.*(frame_now-signs.paused-signs.seen)", 1),
]


def build_notebook():
    with zipfile.ZipFile(str(V10)) as package:
        notebook = json.loads(package.read("live_inference.ipynb").decode("utf-8"))
    sources = ["".join(cell["source"]) for cell in notebook["cells"]]
    for old, new, count in EDITS:
        found = sum(s.count(old) for s in sources)
        if found != count:
            raise SystemExit("Mẫu V10 xuất hiện {} lần, cần {}: {!r}".format(found, count, old[:70]))
        sources = [s.replace(old, new) for s in sources]
    for cell, source in zip(notebook["cells"], sources):
        cell["source"] = source.splitlines(keepends=True)
        if cell["cell_type"] == "code":
            compile(source, "notebook", "exec")
    return json.dumps(notebook, ensure_ascii=False, indent=1) + "\n"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--package", action="store_true")
    args = parser.parse_args()
    text = build_notebook()
    NOTEBOOK.write_text(text, encoding="utf-8", newline="\n")
    print("Notebook", NOTEBOOK.name)
    if not args.package:
        return
    if PACKAGE.exists():
        raise SystemExit("Đã có {}. Đổi tên gói cũ trước.".format(PACKAGE.name))
    with zipfile.ZipFile(str(V10)) as old:
        files = {n: old.read(n) for n in old.namelist() if not n.endswith("/")}
    frozen = {n: hashlib.sha256(d).hexdigest() for n, d in files.items() if n != "live_inference.ipynb"}
    files["live_inference.ipynb"] = text.encode("utf-8")
    for name in ADDED:
        files[name] = (ROOT / name).read_bytes()
    files["docs/jet5-v11/README.md"] = (ROOT / "docs/jet5-v11/README.md").read_bytes()
    files["SHA256SUMS"] = "".join("{}  {}\n".format(hashlib.sha256(files[n]).hexdigest(), n)
                                  for n in sorted(files)).encode()
    with zipfile.ZipFile(str(PACKAGE), "x", zipfile.ZIP_DEFLATED) as new:
        for name in sorted(files):
            new.writestr(name, files[name])
    with zipfile.ZipFile(str(PACKAGE)) as check:
        if check.testzip() is not None:
            raise SystemExit("Gói lỗi")
        for name, digest in frozen.items():
            if hashlib.sha256(check.read(name)).hexdigest() != digest:
                raise SystemExit("Tệp V10 bị đổi: " + name)
    print(PACKAGE, PACKAGE.stat().st_size, len(files), "tệp")


if __name__ == "__main__":
    main()
