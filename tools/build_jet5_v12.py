"""Generate the V12 notebook and package from the frozen V11 package.

V10 and V11 are only read: the V11 notebook comes out of its zip, every
replacement must match exactly, and an existing package is never overwritten.
Usage: python tools/build_jet5_v12.py [--package]
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


ROOT = Path(__file__).resolve().parents[1]
V11 = ROOT / ".local/live-inference-jet5-signs11.zip"
PACKAGE = ROOT / ".local/live-inference-jet5-signs12.zip"
NOTEBOOK = ROOT / "live_inference_v12.ipynb"
ADDED = ["runtime/jet5_lane_v12.py", "runtime/jet5_guide_v12.py", "runtime/jet5_corner_v12.py",
         "runtime/jet5_turn_v12.py", "runtime/jet5_v12.json", "docs/jet5-v12/README.md"]
TEXT = ("v12_order", "v12_order_from", "v12_mode", "corner_source", "reverse_count", "ban_px",
        "v12_event", "gear")
NUMBER = ("corner_z_m", "corner_side_m", "corner_speed_mps", "pose_x_m", "pose_y_m",
          "turn_psi_deg", "turn_clearance_m", "wide_shift_m")

EDITS = [
    ("LIVE_JET5_SIGNS_11", "LIVE_JET5_SIGNS_12", 2),
    ("V11 chạy giữa đường và khóa ga khi gặp đèn đỏ. Tham số nằm trong `runtime/jet5_v11.json`. "
     "**Bản này chưa thử trên xe**: đọc `docs/jet5-v11/README.md` trước khi chạy.",
     "V12 thêm khóa góc cua, lấy rộng, rẽ khi gặp biển cấm và **tự lùi có đánh lái**. Tham số nằm trong "
     "`runtime/jet5_v12.json`. **Bản này chưa thử trên xe**: đọc `docs/jet5-v12/README.md`, kê bánh thử "
     "đổi chiều trước khi đặt xuống sàn.", 1),
    ("from runtime.jet5_lane_v11 import (Jet5LaneAssistV11 as Jet5LaneAssist,",
     "from runtime.jet5_lane_v12 import (Jet5LaneAssistV12 as Jet5LaneAssist,", 1),
    ("if ASSIST_VERSION != 11:", "if ASSIST_VERSION != 12:", 1),
    ("trong live-v11.", "trong live-v12.", 1),
    ("Jet5 V11", "Jet5 V12", 1),
    ("V11 tắt", "V12 tắt", 1),
    ('" · V11 "', '" · V12 "', 1),
    ('"V11 " + stop_reason', '"V12 " + stop_reason', 1),
    ("JET5 V11 |", "JET5 V12 |", 1),
    ("V11 CHECKING EDGE", "V12 CHECKING EDGE", 1),
    ("V11 đánh dấu góc", "V12 đánh dấu góc", 1),
    ('            "jet5_v11": dict(_lane_assist.cfg) if _lane_assist is not None else None,\n',
     '            "jet5_v11": dict(_lane_assist.cfg) if _lane_assist is not None else None,\n'
     '            "jet5_v12": dict(_lane_assist.v12) if _lane_assist is not None else None,\n', 1),
    ('''                    # Restart from the lowest speed after a green.
                    drive_controller.reset(initial_throttle=0.0)
''', '''                    # Restart from the lowest speed after a green.
                    drive_controller.reset(initial_throttle=0.0)
                gear = lane_assist.gear if lane_assist is not None else 1
                if gear < 1 and not light_hold:
                    applied_throttle = 0.0
                    # The turn plan reverses without the operator. Only a fresh
                    # picture, no other stop and an allowed speed may do that.
                    if (gear < 0 and not safety_stop and max_throttle >= .10
                            and time.monotonic()-frame_now < BACKUP_GAP):
                        applied_throttle = -min(.10, lane_assist.v12["reverse_throttle"])
''', 1),
    ('''            corner = signs.visible_corner if signs else None
            if signs is not None:
''', '''            v12 = lane_assist.report() if lane_assist is not None else {}
            if v12:
                cv2.putText(display_frame, "V12 {} {} | GOC {} {} | HO {} | {}".format(
                    v12["v12_order"].upper() or "-", v12["v12_mode"] or "-",
                    "-" if v12["corner_z_m"] is None else "{:.2f}m".format(v12["corner_z_m"]),
                    v12["corner_source"],
                    "-" if v12["turn_clearance_m"] is None else "{:+.2f}m".format(v12["turn_clearance_m"]),
                    {1: "TIEN", 0: "NGHI", -1: "LUI"}[v12["gear"]]),
                    (8, 172), cv2.FONT_HERSHEY_SIMPLEX, .40,
                    (0, 140, 255) if v12["gear"] < 1 else (0, 255, 0), 1, cv2.LINE_AA)
            corner = signs.visible_corner if signs else None
            if signs is not None:
''', 1),
    ('''                "light_hold": light_hold,
                "crosswalk_m"''', '''                "light_hold": light_hold,
                "v12_report": v12,
                "crosswalk_m"''', 1),
    ('    "light_hold", "crosswalk_m",\n',
     '    "light_hold", "crosswalk_m",\n    '+", ".join('"{}"'.format(k) for k in TEXT+NUMBER)+",\n", 1),
    ('        "light_hold": telemetry.get("light_hold", ""),\n',
     '        "light_hold": telemetry.get("light_hold", ""),\n'
     + "".join('        "{0}": (telemetry.get("v12_report") or {{}}).get("{0}", ""),\n'.format(k) for k in TEXT)
     + "".join('        "{0}": _fmt((telemetry.get("v12_report") or {{}}).get("{0}"), 3),\n'.format(k)
               for k in NUMBER), 1),
]


def build_notebook():
    with zipfile.ZipFile(str(V11)) as package:
        notebook = json.loads(package.read("live_inference.ipynb").decode("utf-8"))
    sources = ["".join(cell["source"]) for cell in notebook["cells"]]
    for old, new, count in EDITS:
        found = sum(s.count(old) for s in sources)
        if found != count:
            raise SystemExit("Mẫu V11 xuất hiện {} lần, cần {}: {!r}".format(found, count, old[:70]))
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
    with zipfile.ZipFile(str(V11)) as old:
        files = {n: old.read(n) for n in old.namelist() if not n.endswith("/")}
    files.pop("SHA256SUMS")
    frozen = {n: hashlib.sha256(d).hexdigest() for n, d in files.items() if n != "live_inference.ipynb"}
    files["live_inference.ipynb"] = text.encode("utf-8")
    for name in ADDED:
        files[name] = (ROOT / name).read_bytes()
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
                raise SystemExit("Tệp V10/V11 bị đổi: " + name)
    print(PACKAGE, PACKAGE.stat().st_size, len(files), "tệp")


if __name__ == "__main__":
    main()
