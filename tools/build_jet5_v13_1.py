"""Generate the V13.1 notebook and package from the frozen V13 package.

V10 to V13 are only read. Every replacement must match exactly and an
existing package is never overwritten.
Usage: python tools/build_jet5_v13_1.py [--package]
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


ROOT = Path(__file__).resolve().parents[1]
V13 = ROOT / ".local/live-inference-jet5-signs13.zip"
V13_SHA256 = "6243230eeafdd7da2b41c92b4d5ebdb4db264fb47e556f62655d86eb31d21236"
PACKAGE = ROOT / ".local/live-inference-jet5-signs13-1.zip"
NOTEBOOK = ROOT / "live_inference_v13_1.ipynb"
ADDED = ["runtime/jet5_lane_v13_1.py", "runtime/jet5_guide_v13_1.py", "docs/jet5-v13-1/README.md",
         "docs/jet5-v13/README.md"]       # The last one now carries a warning.

EDITS = [
    ("LIVE_JET5_SIGNS_13", "LIVE_JET5_SIGNS_13_1", 2),
    ("V13 giữ V12 và thêm một việc:", "V13.1 sửa lỗi của V13 khi gặp biển cấm. Bản này giữ V12 và thêm một việc:", 1),
    ("docs/jet5-v13/README.md", "docs/jet5-v13-1/README.md", 1),
    ("from runtime.jet5_lane_v13 import (Jet5LaneAssistV13 as Jet5LaneAssist,",
     "from runtime.jet5_lane_v13_1 import (Jet5LaneAssistV13_1 as Jet5LaneAssist,", 1),
    ("if ASSIST_VERSION != 13:", 'if ASSIST_VERSION != "13.1":', 1),
    ("trong live-v13.", "trong live-v13-1.", 1),
    ("Jet5 V13", "Jet5 V13.1", 1),
    ("V13 tắt", "V13.1 tắt", 1),
    ('" · V13 "', '" · V13.1 "', 1),
    ('"V13 " + stop_reason', '"V13.1 " + stop_reason', 1),
    ("JET5 V13 |", "JET5 V13.1 |", 1),
    ("V13 CHECKING EDGE", "V13.1 CHECKING EDGE", 1),
    ("V13 đánh dấu góc", "V13.1 đánh dấu góc", 1),
    ('"V13 {} {} | GOC', '"V13.1 {} {} | GOC', 1),
]


def build_notebook():
    if hashlib.sha256(V13.read_bytes()).hexdigest() != V13_SHA256:
        raise SystemExit("Gói V13 không còn như lúc giao")
    with zipfile.ZipFile(str(V13)) as package:
        notebook = json.loads(package.read("live_inference.ipynb").decode("utf-8"))
    sources = ["".join(cell["source"]) for cell in notebook["cells"]]
    for old, new, count in EDITS:
        found = sum(s.count(old) for s in sources)
        if found != count:
            raise SystemExit("Mẫu V13 xuất hiện {} lần, cần {}: {!r}".format(found, count, old[:70]))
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
    with zipfile.ZipFile(str(V13)) as old:
        files = {n: old.read(n) for n in old.namelist() if not n.endswith("/")}
    files.pop("SHA256SUMS")
    frozen = {n: hashlib.sha256(d).hexdigest() for n, d in files.items() if n not in ("live_inference.ipynb", "docs/jet5-v13/README.md")}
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
                raise SystemExit("Tệp V10-V13 bị đổi: " + name)
    print(PACKAGE, PACKAGE.stat().st_size, len(files), "tệp")


if __name__ == "__main__":
    main()
