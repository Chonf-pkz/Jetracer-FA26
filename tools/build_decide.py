"""Pack the Bai 3 program for a car: python tools/build_decide.py -> .local/bai3-<date>.zip

Unzip on the car into a new folder; nothing of an earlier package is touched.
"""
import ast
import hashlib
from pathlib import Path
import time
import zipfile

ROOT = Path(__file__).resolve().parents[1]
FILES = {"tools/decide_drive.py": "decide_drive.py", "tools/lidar_drive.py": "lidar_drive.py",
         "tools/lidar_raw_check.py": "lidar_raw_check.py", "configs/smartcity_gap.json": "smartcity_gap.json",
         "runtime/jet5_v11.json": "runtime/jet5_v11.json", "runtime/jet5_v12.json": "runtime/jet5_v12.json"}


def imported(path):
    """Local runtime modules a file imports, also inside functions."""
    tree = ast.parse(path.read_text(encoding="utf-8"), feature_version=(3, 6))
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            package = (node.module or "") if node.level == 0 else "runtime" + ("." + node.module if node.module else "")
            if package == "runtime":
                for alias in node.names:
                    yield alias.name
            elif package.startswith("runtime."):
                yield package.split(".")[1]


def collect():
    files = dict(FILES)
    waiting = [ROOT / name for name in FILES if name.endswith(".py")] + [ROOT / "runtime" / "__init__.py"]
    while waiting:
        path = waiting.pop()
        name = path.relative_to(ROOT).as_posix()
        files.setdefault(name, name)
        waiting += [ROOT / "runtime" / (m + ".py") for m in imported(path) if "runtime/{}.py".format(m) not in files]
    return {target: (ROOT / source).read_bytes().replace(b"\r\n", b"\n") for source, target in files.items()}


def build(out):
    files = collect()
    files["SHA256SUMS"] = "".join("{}  {}\n".format(hashlib.sha256(files[n]).hexdigest(), n) for n in sorted(files)).encode()
    out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(str(out), "x", zipfile.ZIP_DEFLATED) as package:
        for name in sorted(files):
            package.writestr(name, files[name])
    return sorted(files)


if __name__ == "__main__":
    target = ROOT / ".local" / time.strftime("bai3-%Y%m%d-%H%M.zip")
    print("\n".join(build(target)))
    print(target, target.stat().st_size)
