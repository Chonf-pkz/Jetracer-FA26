"""Repack a finished notebook package so it sees through "camera 5" on another car.

    python tools/build_jet5_camera.py .local/live-inference-jet5-signs12.zip

The given package is only read. In the copy <name>-cam5.zip one import line and
the build label change, two files are added, everything else keeps its bytes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import zipfile


ROOT = Path(__file__).resolve().parents[1]
IMPORT = "from jetcam.csi_camera import CSICamera\n"
CAMERA = ("# Ảnh của xe này được nắn theo camera xe 5, chỉ trong notebook này.\n"
          "from runtime.jet5_camera import camera_class as _jet5_camera_class\n"
          "CSICamera = _jet5_camera_class()\n")
LABEL = re.compile(r"\bLIVE_JET5_SIGNS_\d+\b")
ADDED = ("runtime/jet5_camera.py", "runtime/jet5_camera.json")


def edit(notebook):
    sources = ["".join(cell["source"]) for cell in notebook["cells"]]
    if sum(s.count(IMPORT) for s in sources) != 1:
        raise SystemExit("Notebook không có đúng một dòng: "+IMPORT.strip())
    for cell, source in zip(notebook["cells"], sources):
        source = LABEL.sub(lambda m: m.group(0)+"_CAM5", source.replace(IMPORT, CAMERA))
        cell["source"] = source.splitlines(keepends=True)
        if cell["cell_type"] == "code":
            compile(source, "notebook", "exec")
    return notebook


def build(package, out, root=ROOT):
    with zipfile.ZipFile(str(package)) as old:
        files = {n: old.read(n) for n in old.namelist() if not n.endswith("/")}
    files.pop("SHA256SUMS")
    frozen = {n: d for n, d in files.items() if n != "live_inference.ipynb"}
    notebook = edit(json.loads(files["live_inference.ipynb"].decode("utf-8")))
    files["live_inference.ipynb"] = (json.dumps(notebook, ensure_ascii=False, indent=1)+"\n").encode("utf-8")
    for name in ADDED:
        if name in files:
            raise SystemExit("Gói đã có "+name)
        files[name] = (root/name).read_bytes()
    files["SHA256SUMS"] = "".join("{}  {}\n".format(hashlib.sha256(files[n]).hexdigest(), n)
                                  for n in sorted(files)).encode()
    with zipfile.ZipFile(str(out), "x", zipfile.ZIP_DEFLATED) as new:
        for name in sorted(files):
            new.writestr(name, files[name])
    with zipfile.ZipFile(str(out)) as check:
        if any(check.read(n) != d for n, d in frozen.items()):
            raise SystemExit("Tệp cũ bị đổi")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("package", type=Path)
    args = parser.parse_args()
    if not (ROOT/ADDED[1]).is_file():
        raise SystemExit("Chưa có {}. Chạy tools/fit_jet5_camera.py trước.".format(ADDED[1]))
    out = args.package.with_name(args.package.stem+"-cam5.zip")
    if out.exists():
        raise SystemExit("Đã có {}. Đổi tên gói cũ trước.".format(out.name))
    build(args.package, out)
    print(out, out.stat().st_size)


if __name__ == "__main__":
    main()
