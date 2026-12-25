# Camera-only Smart City

JetRacer Nano chạy bám viền cam, chọn nhánh theo biển và giám sát góc quay bằng camera. Điểm vào hiện tại là R5 revision 7. ROS Melodic cấp lệnh motor và ghi odometry để phân tích sau lượt thử. [Phân tích lượt 121041](jetson/r5_offline/reports/121041.md)

| Thư mục | Nội dung |
| --- | --- |
| [jetson/](jetson/) | R5, bản V4 clean để đối chiếu, notebook preview, runtime CSI/TensorRT, cầu nối ROS và cấu hình BEV |
| [jetson/models/camera_v4/](jetson/models/camera_v4/) | Bộ điều khiển làn, logic rẽ, cấu hình và danh sách ảnh dùng để kiểm tra engine |
| [jetson/r5_offline/](jetson/r5_offline/) | Mô phỏng giao lộ và chữ U, kiểm tra bridge, đọc log R5, kiểm chuẩn mặt sàn và báo cáo đã tổng hợp |
| [training/](training/README.md) | Thu ảnh, phát lại để đánh giá, huấn luyện và xuất ONNX trên PC. Pipeline thu và train này độc lập với cấu hình chạy R5 |
| [tools/](tools/README.md) | Tải log về Windows, phân tích lượt chạy, trích ROS bag và chạy lại bộ thử V4 |

## Cài lên Jetson

Từ thư mục gốc của repo đang ở branch `camera_only`, tạo ZIP triển khai và gửi từ PowerShell.

```powershell
git archive --format=zip -o JetRacer-camera-only.zip HEAD:camera_only/jetson
scp .\JetRacer-camera-only.zip jetson@jetracer-2:/home/jetson/Dekisugi/
```

Trên Jetson đã có cấu hình camera riêng, giữ `camera_ground.json` đang dùng.

```bash
cd /home/jetson/Dekisugi
unzip -o JetRacer-camera-only.zip -x models/camera_v4/camera_ground.json
python3 build_camera_v4.py
python3 camera_drive_r5.py --tee right --speed 0.08
```

Nếu thư mục trên xe đã chạy R5, giữ lại `ego_lane.onnx`, `traffic_signs.onnx` và bốn ảnh `smoke_*.jpg` trong `models/camera_v4/`. Khi cài mới, chép các file này từ bản triển khai của đội và bỏ tùy chọn `-x`. Kiểm tra bốn mốc mặt sàn trước khi bật motor. Khi muốn chạy thử, thêm `--drive --camera-checked` theo hướng dẫn vận hành. TensorRT engine được tạo trên Jetson cho đúng phiên bản môi trường. [Hướng dẫn R5](jetson/README_R5.md)

## Kiểm thử trên PC

Từ `camera_only/`, cài `numpy` và `opencv-python` rồi chạy các phép thử CPU.

```powershell
python jetson/r5_offline/test_preview_r5.py
python jetson/r5_offline/test_turn_r5.py --full
python jetson/r5_offline/test_u_r5.py
python tools/check_lane_control.py
Push-Location training
python -m unittest discover -s tests -p "test_camera_*.py"
Pop-Location
```

Model ONNX, ảnh kiểm tra model, log thật, ROS bag, dữ liệu train và engine TensorRT được lưu ngoài Git. Nhật ký phát triển được tổng hợp trong [báo cáo R5](jetson/r5_offline/reports/).
