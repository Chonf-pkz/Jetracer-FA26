#!/usr/bin/env bash
# Start the runtime container on a Jetson Nano car.
#
#   bash run.sh                 # project folder = ~/Dekisugi
#   bash run.sh /path/to/project
#   PRIVILEGED=1 bash run.sh    # fallback if I2C/GPIO access is refused
#
# Then open http://<car-IP>:8889 and paste the token this script prints.
set -euo pipefail

IMAGE="${IMAGE:-jetracer-runtime:r32.5}"
NAME="${NAME:-jetracer}"
PROJECT_DIR="$(readlink -f "${1:-$HOME/Dekisugi}")"

DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi

# The image is built for L4T R32.5; other host versions mount mismatched CUDA/camera libraries.
if ! grep -q "R32 (release), REVISION: 5\." /etc/nv_tegra_release; then
    echo "Cảnh báo: xe này không chạy L4T R32.5.x (JetPack 4.5.x):" >&2
    head -1 /etc/nv_tegra_release >&2
    echo "Image được build cho R32.5, có thể lỗi CUDA/camera. Flash lại xe về JetPack 4.5.1." >&2
fi

if [ ! -d "$PROJECT_DIR" ]; then
    echo "Không thấy thư mục project: $PROJECT_DIR" >&2
    exit 1
fi

HW_ARGS=(-v /tmp/argus_socket:/tmp/argus_socket)
if [ "${PRIVILEGED:-0}" = "1" ]; then
    HW_ARGS+=(--privileged)
else
    for dev in /dev/i2c-1 /dev/video0; do
        [ -e "$dev" ] && HW_ARGS+=(--device "$dev")
    done
fi

$DOCKER rm -f "$NAME" >/dev/null 2>&1 || true
$DOCKER run -d --name "$NAME" \
    --runtime nvidia \
    --network host \
    --restart unless-stopped \
    "${HW_ARGS[@]}" \
    -v "$PROJECT_DIR":/workspace \
    "$IMAGE"

echo "Đang khởi động Jupyter..."
for _ in $(seq 1 30); do
    TOKEN="$($DOCKER logs "$NAME" 2>&1 | grep -o ':8889/?token=[0-9a-f]*' | tail -1 | sed 's/.*token=//' || true)"
    [ -n "$TOKEN" ] && URL="http://127.0.0.1:8889/?token=$TOKEN"
    [ -n "$URL" ] && break
    sleep 1
done

if [ -n "${URL:-}" ]; then
    IP="$(hostname -I | awk '{print $1}')"
    echo "Mở trên laptop: ${URL/127.0.0.1/$IP}"
else
    echo "Chưa thấy Jupyter. Xem log: $DOCKER logs $NAME" >&2
    exit 1
fi
