#!/usr/bin/env bash
# Collect a Jetson car's software/hardware environment for Docker image work.
#
# Usage (on the car, no sudo needed):
#   bash collect_jetson_env.sh <car-name>      e.g. bash collect_jetson_env.sh xe-cu
#
# Output: jetson-env-<car-name>.tar.gz in the current directory. Send that file back.
# The script only reads; it installs and changes nothing. It does not collect
# environment variables, Wi-Fi settings, or passwords.

set -u

CAR="${1:-}"
if [ -z "$CAR" ]; then
    echo "Thiếu tên xe. Ví dụ: bash collect_jetson_env.sh xe-cu" >&2
    exit 1
fi

OUT="jetson-env-${CAR}"
rm -rf "$OUT"
mkdir -p "$OUT"

# run <file> <command...>: append a header and the command's output, never fail.
run() {
    local file="$OUT/$1"; shift
    {
        echo "\$ $*"
        timeout 60 bash -c "$*" 2>&1 || echo "[exit code $?]"
        echo
    } >> "$file"
}

PY="$(command -v python3 || echo python3)"

echo "[1/8] Hệ điều hành, JetPack, phần cứng"
run system.txt "cat /etc/nv_tegra_release"
run system.txt "cat /proc/device-tree/model; echo"
run system.txt "uname -a"
run system.txt "cat /etc/os-release"
run system.txt "dpkg-query -W -f='\${Package} \${Version}\n' 'nvidia-l4t-*' 'nvidia-jetpack*'"
run system.txt "nvpmodel -q"
run system.txt "free -h"
run system.txt "df -h /"
run system.txt "swapon --show"
run system.txt "id"

echo "[2/8] CUDA, cuDNN, TensorRT"
run cuda.txt "ls -l /usr/local/ | grep -i cuda"
run cuda.txt "cat /usr/local/cuda/version.txt"
run cuda.txt "/usr/local/cuda/bin/nvcc --version"
run cuda.txt "dpkg -l | grep -iE 'cuda-toolkit|cuda-runtime|libcudnn|tensorrt|libnvinfer|python3-libnvinfer|vpi|opencv'"

echo "[3/8] Python và pip"
run python.txt "which -a python3 python pip3 pip"
run python.txt "$PY --version"
run python.txt "$PY -m pip --version"
run python.txt "ls /usr/lib/python3*/dist-packages /usr/local/lib/python3*/dist-packages 2>/dev/null | head -300"
"$PY" -m pip freeze > "$OUT/pip-freeze.txt" 2>&1
"$PY" -m pip list --user > "$OUT/pip-list-user.txt" 2>&1
"$PY" -m pip list -e > "$OUT/pip-list-editable.txt" 2>&1
dpkg -l > "$OUT/dpkg-list.txt" 2>&1

echo "[4/8] Thư viện project dùng (version + nơi cài)"
cat > "$OUT/.probe.py" <<'EOF'
import importlib, sys
print("python", sys.version.replace("\n", " "))
print("executable", sys.executable)
print("OPENBLAS_CORETYPE =", __import__("os").environ.get("OPENBLAS_CORETYPE"))
for name in ["numpy", "cv2", "onnxruntime", "tensorrt", "pycuda", "torch",
             "jetcam", "jetracer", "adafruit_servokit", "board", "busio",
             "traitlets", "ipywidgets", "matplotlib", "IPython", "notebook",
             "jupyterlab", "PIL"]:
    print("importing", name, "...", flush=True)
    try:
        m = importlib.import_module(name)
        print("OK      {:<18} {:<14} {}".format(name, str(getattr(m, "__version__", "?")),
                                           getattr(m, "__file__", "?")))
    except Exception as e:
        print("MISSING {:<18} {}: {}".format(name, type(e).__name__, e))
try:
    import onnxruntime as ort
    print("onnxruntime providers:", ort.get_available_providers())
    print("onnxruntime device:", ort.get_device())
except Exception as e:
    print("onnxruntime providers: n/a", e)
try:
    import cv2
    info = cv2.getBuildInformation()
    print("\n----- cv2 build information -----")
    print(info)
except Exception as e:
    print("cv2 build info: n/a", e)
EOF
# Run without and with the OpenBLAS workaround: numpy on Jetson Nano can die
# with "Illegal instruction" (exit 132) unless OPENBLAS_CORETYPE=ARMV8 is set.
run modules.txt "env -u OPENBLAS_CORETYPE $PY -u $OUT/.probe.py"
run modules-openblas-armv8.txt "OPENBLAS_CORETYPE=ARMV8 $PY -u $OUT/.probe.py"
rm -f "$OUT/.probe.py"

# Where environment tweaks such as OPENBLAS_CORETYPE / LD_PRELOAD are set
# (only matching lines, never whole files).
run envsetup.txt "grep -nE 'OPENBLAS|LD_PRELOAD|LD_LIBRARY_PATH|PYTHONPATH|CUDA' ~/.bashrc ~/.profile /etc/environment /etc/profile.d/*.sh 2>/dev/null"
run envsetup.txt "systemctl cat jetcard_jupyter.service"
run envsetup.txt "cat /proc/\$(pgrep -f jupyter | head -1)/environ 2>/dev/null | tr '\0' '\n' | grep -E '^(OPENBLAS|LD_PRELOAD|LD_LIBRARY_PATH|PYTHONPATH|PATH|HOME|USER)='"

echo "[5/8] Camera"
run camera.txt "ls -l /dev/video*"
run camera.txt "v4l2-ctl --list-devices"
run camera.txt "systemctl is-active nvargus-daemon"
run camera.txt "ls -l /tmp/argus_socket"
run camera.txt "gst-inspect-1.0 nvarguscamerasrc | head -20"
run camera.txt "gst-launch-1.0 -e nvarguscamerasrc num-buffers=30 ! 'video/x-raw(memory:NVMM),width=640,height=480,framerate=30/1' ! fakesink"

echo "[6/8] I2C / servo"
run i2c.txt "ls -l /dev/i2c-*"
run i2c.txt "getent group i2c gpio video"
run i2c.txt "i2cdetect -y -r 1"
run i2c.txt "i2cdetect -y -r 0"

echo "[7/8] Docker"
run docker.txt "docker --version"
run docker.txt "docker info"
run docker.txt "cat /etc/docker/daemon.json"
run docker.txt "dpkg -l | grep -iE 'nvidia-container|nvidia-docker|docker'"
run docker.txt "docker images"

echo "[8/8] Jupyter và project"
run project.txt "jupyter --version"
run project.txt "systemctl list-units --type=service --all | grep -iE 'jupyter|jetcard|jetbot|jetracer'"
run project.txt "ls -la ~/Dekisugi ~/jetracer ~/jetcam ~/jetcard 2>/dev/null"
run project.txt "cd ~/jetracer 2>/dev/null && git log -1 --oneline"
run project.txt "cd ~/jetcam 2>/dev/null && git log -1 --oneline"

tar -czf "${OUT}.tar.gz" "$OUT"
echo
echo "Xong. Gửi file này: $(pwd)/${OUT}.tar.gz"
