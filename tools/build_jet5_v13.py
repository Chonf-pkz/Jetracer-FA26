"""Generate the V13 notebook and package from the frozen V12 package.

V10, V11 and V12 are only read. Every replacement must match exactly and an
existing package is never overwritten.
Usage: python tools/build_jet5_v13.py [--package]
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


ROOT = Path(__file__).resolve().parents[1]
V12 = ROOT / ".local/live-inference-jet5-signs12.zip"
V12_SHA256 = "b320092fc1502b01f37c13d32a402cd765281953a0c5237cc912257eb5f1c8a4"
PACKAGE = ROOT / ".local/live-inference-jet5-signs13.zip"
NOTEBOOK = ROOT / "live_inference_v13.ipynb"
ADDED = ["runtime/jet5_lane_v13.py", "runtime/jet5_guide_v13.py", "runtime/jet5_corner_v13.py",
         "runtime/jet5_v13.json", "docs/jet5-v13/README.md"]
TEXT = ("look_mode", "look_why", "look_count", "found_by")
NUMBER = ("look_moved_m", "sign_z_m")

EDITS = [
    ("LIVE_JET5_SIGNS_12", "LIVE_JET5_SIGNS_13", 2),
    ("V12 thêm khóa góc cua, lấy rộng, rẽ khi gặp biển cấm và **tự lùi có đánh lái**. Tham số nằm trong "
     "`runtime/jet5_v12.json`. **Bản này chưa thử trên xe**: đọc `docs/jet5-v12/README.md`, kê bánh thử "
     "đổi chiều trước khi đặt xuống sàn.",
     "V13 giữ V12 và thêm một việc: có biển rẽ mà chưa thấy lối thì **tự lùi lại hoặc nhích tới để tìm**. "
     "Tham số thêm nằm trong `runtime/jet5_v13.json`. **Bản này chưa thử trên xe**: đọc "
     "`docs/jet5-v13/README.md`, kê bánh thử đổi chiều trước khi đặt xuống sàn.", 1),
    ("from runtime.jet5_lane_v12 import (Jet5LaneAssistV12 as Jet5LaneAssist,",
     "from runtime.jet5_lane_v13 import (Jet5LaneAssistV13 as Jet5LaneAssist,", 1),
    ("if ASSIST_VERSION != 12:", "if ASSIST_VERSION != 13:", 1),
    ("trong live-v12.", "trong live-v13.", 1),
    ("Jet5 V12", "Jet5 V13", 1),
    ("V12 tắt", "V13 tắt", 1),
    ('" · V12 "', '" · V13 "', 1),
    ('"V12 " + stop_reason', '"V13 " + stop_reason', 1),
    ("JET5 V12 |", "JET5 V13 |", 1),
    ("V12 CHECKING EDGE", "V13 CHECKING EDGE", 1),
    ("V12 đánh dấu góc", "V13 đánh dấu góc", 1),
    ('"V12 {} {} | GOC', '"V13 {} {} | GOC', 1),
    ('            "jet5_v12": dict(_lane_assist.v12) if _lane_assist is not None else None,\n',
     '            "jet5_v12": dict(_lane_assist.v12) if _lane_assist is not None else None,\n'
     '            "jet5_v13": dict(_lane_assist.v13) if _lane_assist is not None else None,\n', 1),
    ('"turn_clearance_m", "wide_shift_m",\n',
     '"turn_clearance_m", "wide_shift_m",\n    '+", ".join('"{}"'.format(k) for k in TEXT+NUMBER)+",\n", 1),
    ('        "wide_shift_m": _fmt((telemetry.get("v12_report") or {}).get("wide_shift_m"), 3),\n',
     '        "wide_shift_m": _fmt((telemetry.get("v12_report") or {}).get("wide_shift_m"), 3),\n'
     + "".join('        "{0}": (telemetry.get("v12_report") or {{}}).get("{0}", ""),\n'.format(k) for k in TEXT)
     + "".join('        "{0}": _fmt((telemetry.get("v12_report") or {{}}).get("{0}"), 3),\n'.format(k)
               for k in NUMBER), 1),
]


def build_notebook():
    if hashlib.sha256(V12.read_bytes()).hexdigest() != V12_SHA256:
        raise SystemExit("Gói V12 không còn là bản đã chạy tốt")
    with zipfile.ZipFile(str(V12)) as package:
        notebook = json.loads(package.read("live_inference.ipynb").decode("utf-8"))
    sources = ["".join(cell["source"]) for cell in notebook["cells"]]
    for old, new, count in EDITS:
        found = sum(s.count(old) for s in sources)
        if found != count:
            raise SystemExit("Mẫu V12 xuất hiện {} lần, cần {}: {!r}".format(found, count, old[:70]))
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
    with zipfile.ZipFile(str(V12)) as old:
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
                raise SystemExit("Tệp V10-V12 bị đổi: " + name)
    print(PACKAGE, PACKAGE.stat().st_size, len(files), "tệp")


if __name__ == "__main__":
    main()
