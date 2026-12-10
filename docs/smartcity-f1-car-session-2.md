# F1 — Sổ tay buổi 2 tại xe

Buổi 1 (10/12/2026) đã chứng minh recorder chạy được trên `jetracer-5`: camera 20 Hz, LiDAR 8 Hz, bag đóng đúng. Buổi 2 chỉ để đóng các việc còn mở của F1, không làm F2–F4. Bằng chứng buổi 1 nằm ở `benchmark/smartcity-f1/jetracer-5-20261210T093028Z/`. Ngữ cảnh tổng: `docs/smartcity-project-context.md`.

## Bốn câu hỏi buổi này phải trả lời

| # | Câu hỏi | Bước |
|---|---|---|
| Q1 | Lệnh lái có vào bag được không, và bằng cách nào? | 7 |
| Q2 | Một lượt dài 4 phút ghi có trọn vẹn không (dung lượng, tốc độ ghi, không đứt)? | 6 |
| Q3 | `/odom` có đáng tin không, và `/imu`, `/odom_raw` lấy từ đâu? | 4, 5 |
| Q4 | Còn thiếu topic nào để F2 dùng sau này (`camera_info`, `/tf_static`)? | 3, 8 |

Kết quả mong đợi bên dưới là điều công cụ được thiết kế để in ra, kiểm thử giả lập trên laptop. **Không phải số đo trên xe.** Chỉ khối "Kết quả thực tế" bạn dán vào mới là dữ liệu thật.

## Quy ước

| Ký hiệu | Nơi chạy |
|---|---|
| **[LAPTOP]** | Laptop Windows (không có ROS) |
| **[JETSON-T1]** | Terminal 1 trong JupyterLab của Jetson, giữ `slam.launch` |
| **[JETSON-T2]** | Terminal 2 trong JupyterLab của Jetson, mọi lệnh khác |
| **[JETSON-T3]** | Terminal 3, giữ `csi_camera.launch` |

Không chạy notebook Speed Track hay lệnh điều khiển bằng thư viện `jetracer` trong lúc ROS chạy. Servo: tài liệu cũ của bạn cảnh báo không mở PWM quá 600–2400 µs (kẹt cơ khí, sụt áp); đừng bẻ lái kịch hoặc giữ servo bị kẹt.

---

## Bước 0 — [LAPTOP] Chuẩn bị 3 file mới

Chép lên Jetson (thư mục `~/smartcity-f1`, ghi đè bản cũ nếu JupyterLab hỏi):

- `tools/record_run.py` (đã thêm `--preset`, `--expect-mb-per-s`)
- `tools/check_bag.py` (đã sửa thông báo)
- `configs/smartcity_record_jetracer5.json` (preset topic đã kiểm chứng ở buổi 1)

Kết quả thực tế (ghi "đã chép" hoặc lỗi):
```text

```

## Bước 1 — [JETSON-T2] Sao lưu bag buổi 1 trước khi làm gì khác

Bag buổi 1 chỉ nằm trên Jetson. BTC có thể khôi phục xe bất cứ lúc nào (mục 7.2), và dữ liệu không sao lưu sẽ mất.

```bash
find ~ -name "stationary_20261210T093754Z.bag" -o -name "driven_20261210T094048Z.bag" 2>/dev/null
```
```bash
sha256sum $(find ~ -name "stationary_20261210T093754Z.bag" -o -name "driven_20261210T094048Z.bag" 2>/dev/null)
```

Mã băm đã ghi ở buổi 1 (trong `raw-bags.sha256`):
```text
0d1e549696137e357c830e9330a19395f9a71b1215e0bcd5cd7cab15e7c5a374  stationary_20261210T093754Z.bag
bd09ce2f6432233a263cc3e119bbb5cc1d5f3ac85c1dae069191858c1381ba5b  driven_20261210T094048Z.bag
```

Kết quả mong đợi: hai mã băm khớp. Nếu không khớp hoặc không tìm thấy file, **dừng lại và báo**: bag đã bị đổi hoặc mất.

Rồi tải hai file về laptop (JupyterLab: chuột phải → Download, hoặc `scp` nếu SSH dùng được). Lưu ngoài thư mục git; không commit file `.bag` (đã thêm `*.bag` vào `.gitignore`).

Kết quả thực tế:
```text

```

## Bước 2 — [JETSON-T2] Trạng thái an toàn và dung lượng

1. Tắt mọi kernel notebook (**Kernel → Shut Down All Kernels**).
2. Chạy:

```bash
pgrep -af roslaunch
```
Mong đợi: không in gì.
```bash
date
```
```bash
df -h ~
```
```bash
free -m
```

Cần ghi lại: dung lượng trống của `~`. Một lượt 4 phút ảnh thô ≈ 4,5 GB (ngoại suy từ 18,6 MB/s đo ở buổi 1). Nếu trống dưới khoảng 7 GB, xóa các file không cần hoặc dừng lại, vì `record_run.py` sẽ từ chối lượt dài.

Kết quả thực tế:
```text

```

## Bước 3 — Bật LiDAR, SLAM và camera

1. Bật công tắc LiDAR, kiểm tra quay.
2. **[JETSON-T1]**:
```bash
cd ~/catkin_ws && source /opt/ros/melodic/setup.bash && source devel/setup.bash && roslaunch jetracer slam.launch
```
3. **[JETSON-T3]** (camera, như buổi 1):
```bash
cd ~/catkin_ws && source /opt/ros/melodic/setup.bash && source devel/setup.bash && roslaunch jetracer csi_camera.launch
```
Ở buổi 1 `slam.launch` báo `cannot launch node of type [gscam/gscam]` nhưng SLAM và LiDAR vẫn chạy; camera chạy được từ `csi_camera.launch`.

4. **[JETSON-T2]** chụp danh sách topic **sau khi camera đã chạy** (buổi 1 chụp trước nên thiếu topic camera):
```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && cd ~/smartcity-f1 && python3 probe_smartcity_topics.py --output smartcity-topics-02.json
```
```bash
cat ~/smartcity-f1/smartcity-topics-02.json
```
(Nếu `probe_smartcity_topics.py` chưa có trên Jetson từ buổi 1 thì còn đó; không cần chép lại.)

Cần xem trong kết quả: có `/csi_cam_0/camera_info` không (F2 cần để hiệu chỉnh ống kính), và có topic ảnh nén không.

Kết quả thực tế (dán JSON và 30 dòng cuối T1, T3):
```text

```

## Bước 4 — [JETSON-T2] Odometry và IMU, xe **đứng yên** (chỉ đọc)

Mục đích: tìm xem yaw tăng liên tục (đã thấy trong log SLAM buổi 1) đến từ đâu. Đặt xe đứng yên trên mặt phẳng, bánh không chạm tay người.

```bash
rostopic info /imu
```
```bash
rostopic info /odom_raw
```
```bash
rostopic info /motor/lvel
```
```bash
rostopic echo -n 1 /imu/angular_velocity
```
```bash
rostopic echo -n 1 /odom_raw/twist/twist
```
```bash
rostopic echo -n 1 /odom/twist/twist
```
```bash
rostopic echo -n 1 /odom/pose/pose/orientation
```
Đợi 10 giây rồi chạy lại lệnh cuối:
```bash
rostopic echo -n 1 /odom/pose/pose/orientation
```

Cách đọc: nếu `/imu/angular_velocity.z` khác 0 rõ rệt khi xe đứng yên thì gyro đang lệch (bias). Nếu `/odom_raw` bằng 0 và `/odom` vẫn đổi hướng thì EKF hợp nhất chịu ảnh hưởng của IMU. Hai orientation cách nhau 10 giây khác nhau nghĩa là yaw trôi. Đây là chẩn đoán, chưa phải kết luận.

Kết quả thực tế:
```text

```

## Bước 5 — [JETSON-T2] Kiểm tra môi trường Python (chỉ đọc)

```bash
python --version 2>&1; python3 --version 2>&1
```
```bash
python -c "import rosbag; print('python can import rosbag')"
```
```bash
python3 -c "import rosbag; print('python3 can import rosbag')"
```
```bash
python3 -c "import rospy; print('python3 can import rospy')"
```

Quyết định nội dung sau này: chương trình ra quyết định bằng Python 3 có dùng được `rospy` không, và `check_bag.py` chạy bằng interpreter nào.

Kết quả thực tế:
```text

```

## Bước 6 — [JETSON-T2] Ghi lượt dài 4 phút, xe đứng yên

Dry run trước. Lệnh dùng preset và tốc độ ước lượng 18,6 MB/s:

```bash
cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5.json --label long4min --duration 240 --dry-run
```

Mong đợi: danh sách topic, dung lượng trống, dòng "free space lasts about N min". Nếu không đủ chỗ, lệnh từ chối và nêu cần bao nhiêu GB.

Nếu dry run ổn, ghi thật:
```bash
cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5.json --label long4min --duration 240
```
```bash
ls -lh ~/smartcity-f1/runs
```
```bash
df -h ~
```

Kiểm tra bag (dùng interpreter đọc được `rosbag` ở bước 5):
```bash
cd ~/smartcity-f1 && python check_bag.py runs/<TEN_BAG>.bag --topic /scan --topic /odom --topic /csi_cam_0/image_raw --json-output runs/<TEN_BAG>.check.json
```

Cần đọc: bag có đóng đúng không (`finalized`), kích thước so với dự đoán (≈ 4,5 GB), `largest_gaps` của camera và LiDAR, và `coverage` gần 100%. Nếu có khoảng trống dài hoặc `rosbag` báo bỏ message, thẻ SD ghi không kịp; ghi lại nguyên văn.

Kết quả thực tế:
```text

```

## Bước 7 — Lệnh lái có vào bag được không (Q1)

Làm bước này **chỉ khi bước 6 sạch**, và chỉ với cách điều khiển bạn vẫn dùng an toàn. Không dùng hai cách điều khiển cùng lúc (cả hai ghi xuống PCA9685).

Cách khả dĩ theo ghi chú cũ của bạn: tay cầm USB cắm vào VM Ubuntu, `roslaunch jetracer view_slam.launch` chạy trên VM (có `/joy_node` và `/teleop_joy_node`, phát `/cmd_vel`). Khi đó lệnh lái đi qua `/cmd_vel` và vào bag.

Nếu điều khiển bằng notebook `jetracer` thì lệnh lái **không** đi qua `/cmd_vel`. Hãy ghi nhận điều đó thay vì cố vượt qua.

Chạy ghi 30 giây trong khi lái, thêm các topic có thể mang thông tin chấp hành (`/motor/*` là Int32 không có Header; chỉ ghi để xem có dữ liệu không):

```bash
cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5.json --label driven2 --duration 30 --topic /imu --topic /odom_raw --topic /motor/lset --topic /motor/rset --topic /motor/lvel --topic /motor/rvel
```
Rồi:
```bash
cd ~/smartcity-f1 && python check_bag.py runs/<TEN_BAG_DRIVEN2>.bag --topic /scan --topic /odom --topic /cmd_vel --topic /motor/lset --topic /motor/rset --topic /imu --json-output runs/<TEN_BAG_DRIVEN2>.check.json
```

Ngay trước và sau khi lái, để xem xe có thật sự di chuyển theo `/odom`:
```bash
rostopic echo -n 1 /odom/pose/pose/position
```

Cần đọc: `/cmd_vel` có message không (nếu có, số lượng và nguồn); `/motor/lset|rset` có thay đổi theo lệnh lái không; vị trí `/odom` trước và sau lái có khác nhau không. Ghi rõ bạn đã lái bằng cách nào và xe có thật sự chạy không.

Kết quả thực tế:
```text

```

## Bước 8 — [JETSON-T2] Camera info (Q4)

Chỉ đọc, khi `csi_camera.launch` đang chạy:
```bash
rostopic list | grep -i -E "camera_info|compressed|csi"
```
```bash
rostopic echo -n 1 /csi_cam_0/camera_info
```
Cần đọc: có `camera_info` không, và các hệ số `K`, `D` có phải số thật hay toàn 0 (nếu toàn 0 thì chưa hiệu chuẩn; `camera_info_url` trong log camera buổi 1 trỏ tới một file cục bộ).

Kết quả thực tế:
```text

```

## Bước 9 — Dọn dẹp và lấy dữ liệu về

1. Ctrl+C **một lần** ở T3 (camera) rồi T1 (SLAM). Không xóa file `.bag.active` nếu còn.
2. Tải về laptop: mọi file `*.meta.json`, `*.end.json`, `*.check.json`, `smartcity-topics-02.json`, các log; **và** các file `.bag` mới (ngoài thư mục git).
3. Tính mã băm của bag mới để ghi vào một file `raw-bags.sha256` mới (không ghi đè file cũ):
```bash
sha256sum ~/smartcity-f1/runs/*/long4min_*.bag ~/smartcity-f1/runs/*/driven2_*.bag 2>/dev/null || sha256sum ~/smartcity-f1/runs/long4min_*.bag ~/smartcity-f1/runs/driven2_*.bag
```
4. Tắt Jetson bằng `sudo poweroff`.
5. **[LAPTOP]** Xem bag bằng công cụ phát lại (lần đầu trên bag thật; chạy ở thư mục repo):
```powershell
.venv\Scripts\python.exe tools/replay_bag.py <DUONG_DAN_BAG> --out-dir <THU_MUC_MOI> --rate 2
```
Mở `<THU_MUC_MOI>eplay.html`. Nếu báo `Unsupported image encoding`, gửi nguyên văn encoding; nếu báo nhiều topic cùng loại, thêm `--image-topic` hoặc tương tự.

## Gửi lại cho Claude

| Cần gửi | Lấy từ |
|---|---|
| Mã băm hai bag buổi 1 (khớp hay không) | Bước 1 |
| `df -h`, `free -m`, `date` | Bước 2 |
| `smartcity-topics-02.json` | Bước 3 |
| Toàn bộ output bước 4 (kể cả lệnh lỗi) | Bước 4 |
| Output bước 5 | Bước 5 |
| Kết quả dry run, `ls -lh runs`, `df -h` sau lượt dài, báo cáo `check_bag` lượt 4 phút | Bước 6 |
| Cách lái, `/cmd_vel` có message không, vị trí `/odom` trước/sau, báo cáo `check_bag` | Bước 7 |
| Output `camera_info` | Bước 8 |
| Mã băm bag mới | Bước 9 |
| Mọi lỗi, nguyên văn, kèm ghi rõ ở T1/T2/T3 | mọi bước |

## Sau buổi này vẫn chưa có

- Technical Guideline và định dạng log chính thức.
- Khối ra quyết định (8.6e ii): cần pipeline Smart City.
- Phát lại và xem trên laptop (F1.3): cần bag ở laptop và việc xây công cụ đọc.
- Câu trả lời của BTC về ảnh nén và về bản đồ lưu sẵn.
