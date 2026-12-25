# Công cụ thu và phân tích log

Sau khi dừng xe bằng Ctrl+C và chương trình thoát, mở PowerShell Windows từ `camera_only/`.

```powershell
.\tools\download_r5_log.ps1 -Revision 7
```

Script đóng gói lượt có motor mới nhất đúng revision từ `/home/jetson/Dekisugi/records`, tải ZIP về Desktop và kiểm tra SHA256. Dùng `-JetsonHost` để đổi đích và `-Desktop` để đổi thư mục nhận. Nếu PowerShell hạn chế chạy file script, dùng `& ([scriptblock]::Create((Get-Content -Raw -LiteralPath '.\tools\download_r5_log.ps1'))) -Revision 7`.

Giải nén ZIP ra thư mục riêng rồi kiểm tra log. Ví dụ sau dùng thư mục `C:/logs/lane-run` đã giải nén.

```powershell
python jetson/r5_offline/review_run_r5.py C:/logs/lane-run
python tools/kiem_tra_camera_only.py C:/logs/lane-run
```

- `check_lane_control.py` chạy kiểm thử V4, có tùy chọn đối chiếu log cũ.
- `test_simulated_u.py` chứa bài mô phỏng chữ U của V4.
- `evaluate_lane_control.py --record <zip>` phát lại ảnh lưu của bộ điều khiển V4. Chế độ `--compare` đọc hai lượt đã có kết quả inference tại `tools/replay/`.
- `replay_bags.py` trích ảnh, lệnh lái tay và odometry từ ZIP chứa ROS bag. Chạy với `--help` để xem các đối số.
- `audit_camera.py` đọc tập nhãn cũ `tools/annotations_reviewed.zip` và dữ liệu `tools/replay/`. Phần inference nhãn cần backend chạy được với các model trong `jetson/`.
- `moc_san.csv` là mẫu mốc mặt sàn cho công cụ kiểm tra BEV.
