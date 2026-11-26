# Docker runtime cho Jetson Nano

Image chứa đúng môi trường của xe chạy ổn (đo ngày 2026-11-26 bằng
`tools/collect_jetson_env.sh`): JetPack 4.5.1 / L4T R32.5.2, Python 3.6.9,
OpenCV 4.1.1 có GStreamer, numpy 1.19.5, onnxruntime 1.10.0 (CPU), jetcam,
jetracer, Adafruit ServoKit, Jupyter Notebook. Version Python nằm trong
[`requirements-nano.lock`](../../requirements-nano.lock).

**Điều kiện bắt buộc với xe:** host phải chạy **L4T R32.5.x (JetPack 4.5.x)**.
CUDA, TensorRT và plugin camera NVIDIA được mount từ host vào container, nên
Docker không thay được việc đồng bộ JetPack. Kiểm tra: `head -1 /etc/nv_tegra_release`.

## 1. Build trên PC (Windows, Docker Desktop)

Từ thư mục gốc repo, PowerShell:

```powershell
docker buildx build --platform linux/arm64 -f docker/jetson/Dockerfile -t jetracer-runtime:r32.5 --load .
docker save jetracer-runtime:r32.5 -o jetracer-runtime-r32.5.tar
```

Build trên PC dùng giả lập arm64 nên chậm (vài chục phút) nhưng chỉ làm một lần.
Cũng có thể build thẳng trên xe bằng `docker build -f docker/jetson/Dockerfile -t jetracer-runtime:r32.5 .`.

## 2. Đưa image lên xe

Copy `jetracer-runtime-r32.5.tar` lên xe (scp hoặc USB), rồi trên xe:

```bash
sudo docker load -i jetracer-runtime-r32.5.tar
```

Không cần internet trên xe. Giữ file `.tar` này: mọi xe load cùng một file là
có cùng môi trường.

Tuỳ chọn, để không phải gõ `sudo` với docker:
`sudo usermod -aG docker jetson` rồi đăng xuất/đăng nhập lại.

## 3. Chạy

Copy `docker/jetson/run.sh` lên xe, đặt project ở `~/Dekisugi` (như hiện tại), rồi:

```bash
bash run.sh
```

Script kiểm tra version L4T, khởi động container và in link
`http://<IP-xe>:8889/?token=...`. Mở link đó trên laptop, chạy `live_inference.ipynb`
như bình thường. Thư mục `~/Dekisugi` được mount vào container nên model,
records và notebook vẫn nằm trên xe.

- Container tự chạy lại khi xe khởi động lại (`--restart unless-stopped`).
- Jupyter gốc của xe vẫn ở cổng 8888. **Chỉ mở camera ở một nơi**: tắt kernel
  notebook bên 8888 trước khi chạy notebook trong container.
- Lỗi quyền I2C/GPIO: chạy `PRIVILEGED=1 bash run.sh`.
- Dừng: `sudo docker rm -f jetracer`. Xem log: `sudo docker logs jetracer`.

## Khác biệt so với xe gốc

- Dùng Jupyter Notebook cổ điển (cổng 8889) thay vì JupyterLab: ipywidgets 7
  chạy ngay, không cần build extension bằng nodejs.
- `OPENBLAS_CORETYPE=ARMV8` được đặt sẵn trong image, mọi script Python đều
  chạy được, không chỉ notebook.
- Không có ROS, TensorFlow, PyTorch (runtime không dùng). `jetracer` cài từ
  NVIDIA-AI-IOT/jetracer @ `5809b00`; nếu xe gốc có chỉnh sửa trong
  `~/jetracer/jetracer/` thì chưa được đưa vào.
