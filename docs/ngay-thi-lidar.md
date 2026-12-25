# Ngày thi 26/12: bài chỉ dùng LiDAR, xe có ROS

**Chỉ có 10 phút: dùng [sang-mai-10-phut.md](sang-mai-10-phut.md).**

Bộ lái `tools/lidar_drive.py`, chạy qua ROS bằng `tools/lidar_drive_ros.py`. **Mới đạt trên mô phỏng.** Ô ☐ phải làm trên xe thật trước khi tin.

## 1. Cài lên xe (laptop, thư mục repo; ssh hỏi mật khẩu một lần)

```powershell
python tools/deploy_lidar.py jetson@ĐỊA_CHỈ_XE
```

- ☐ Cuối cùng phải là `==READY`. `SELFTEST FAILED` thì không chạy xe.
- ☐ Dòng `one decision`: "9 of 10 under" dưới 60 ms là tốt. Từ 60 đến 125 ms: tối đa `--speed 0.5`. Trên 125 ms: chỉ `--speed 0.3`.

Các lệnh còn lại chạy **trên xe**, trong `~/Dekisugi/lidar-thi`.

## Chuyển giữa bài camera và bài LiDAR

Hai bài thi riêng (người dùng xác nhận 25/12), hai chương trình riêng. **Không bao giờ bật cùng lúc**: cả hai đều điều khiển motor.

- **Camera → LiDAR:** trong notebook camera bấm STOP, rồi Kernel → Shutdown (đóng tab là chưa đủ). Sau đó làm mục 2.
- **LiDAR → camera:** đợi dòng `Log:`, Ctrl+C **một lần** ở cửa sổ `thi.sh ros` và đợi nó thoát hẳn (hoặc bấm **Dừng phiên** nếu bật bằng notebook F2). Sau đó mới mở notebook camera.
- Kiểm tra ROS đã tắt: `pgrep -af roslaunch` không in ra gì.

## 2. Bật ROS

Bật bằng nút trong notebook F2, hoặc ở một cửa sổ riêng:

```bash
bash thi.sh ros
```

Đừng bật cả hai. Đừng chạy `lidar_drive.py` khi ROS đang bật, và đừng gạt công tắc LiDAR.

## 3. Kiểm tra (khoảng 5 phút)

- ☐ `bash thi.sh`: xe đứng yên. Đưa tay trước, trái, phải; `front`, `left`, `right` giảm đúng bên.
- ☐ **Kê bánh hổng**, `bash thi.sh --bench`: lái trái, lái phải, đứng, rồi bánh quay **lùi**.
- ☐ `bash thi.sh --drive --speed 0.3`: cho vào một ngõ cụt, xe tự lùi ra. Dừng bằng Ctrl+C.
- ☐ `--speed 0.5`, rồi `0.8`. Khi thi dùng mức cao nhất đã chạy **hai lượt không chạm**.

## 4. Lượt thi

Chạy nền, rớt Wi-Fi vẫn chạy tiếp, tự dừng sau 230 s, có ghi bag:

```bash
setsid nohup bash thi.sh --drive --speed 0.5 --duration 230 --bag > logs/luot1.txt 2>&1 &
```

- Xem: `tail -f logs/luot1.txt`
- Dừng sớm: `pkill -TERM -f '[l]idar_drive_ros.py'`. Khẩn cấp: nhấc xe, tắt nguồn.
- Đợi dòng `Log:` trong `luot1.txt` rồi mới tắt xe, để bag đóng xong.
- Lượt sau đổi `luot1` thành `luot2`.

Trong `logs`: `decision_*.jsonl` (mỗi dòng: mốc scan, 360 khoảng cách LiDAR, quyết định, lệnh gửi, tốc độ xe báo về) và `run_*.bag` (`/scan`, `/cmd_vel`, `/smartcity/decision`, `/odom_raw`). BTC đòi cả camera thì đổi `--bag` thành `--bag-camera` (khoảng 1,1 GB mỗi phút, cần trống 6 GB).

## 5. Chỉ có 1 đến 2 lần chạy lại thì chỉnh gì

| Thấy | Làm |
|---|---|
| Chạm vật khi đang đi tới | Giảm `--speed` một nấc: 0,8 → 0,5 → 0,3 |
| Dừng quá xa rồi lùi ở khe hẹp | `--stop-distance 0.20` |
| Lao sát vật mới dừng | `--stop-distance 0.35` |
| `already gets commands from ...` | Tắt tự lái hoặc điều khiển tay trong notebook |
| `the LiDAR node sends nothing` | Tắt ROS, bật lại, đợi `/scan` |
| `/tf says the LiDAR is turned ...` | Chạy `bash thi.sh --lidar-yaw SỐ_ĐƯỢC_IN` khi xe đứng yên, đưa tay kiểm tra trái/phải; đúng thì thêm tham số đó vào mọi lệnh |
| `way_out_none` lặp lại | Xe bị bọc kín trong vùng LiDAR thấy; không có tham số nào sửa được |

## Xe không có ROS (dự phòng)

Cùng trình cài. Kiểm tra bằng `python3 lidar_drive.py`, `--bench`, rồi `--drive --speed 0.3`; lượt thi:

```bash
setsid nohup python3 -u lidar_drive.py --drive --speed 0.5 --duration 230 > logs/luot1.txt 2>&1 &
```

## Giới hạn

- Không thấy vật gần hơn 15 cm tính từ tâm LiDAR. Vật thấp hơn mặt quét: người dùng báo bài này không có.
- Không có bản đồ, không biết tuyến phải đi hay hết vòng.
