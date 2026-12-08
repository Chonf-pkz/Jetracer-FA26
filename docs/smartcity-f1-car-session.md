# F1 — Sổ tay buổi làm tại xe (dự kiến 10/12/2026)

Mục tiêu của buổi này: có **dữ liệu thật** để chốt F1.1 (xe thực sự phát những topic nào) và thử F1.2 ở mức nhỏ nhất (ghi một lượt chạy ngắn thành bag, rồi kiểm tra bag trên chính xe).

## Giới hạn: buổi này chứng minh được gì, chưa chứng minh được gì

- Sau buổi này bạn biết: tên topic, kiểu message, tần suất camera/LiDAR, bag ghi được hay không, có đứt quãng hay không, mốc thời gian lệch bao nhiêu.
- **Chưa chứng minh** điều kiện (ii) của mục 8.6(e): dữ liệu cảm biến đi vào pipeline ra quyết định. Pipeline Smart City chưa tồn tại. `runtime/decision_log.py` chỉ là khung, chưa có nơi nào gọi nó.
- Định dạng log và ngưỡng đạt nằm trong Technical Guideline của BTC. Công cụ không tự đặt ngưỡng.
- Các mục "Kết quả mong đợi" bên dưới là **điều công cụ được thiết kế để in ra**, kiểm thử bằng dữ liệu giả trên laptop. Chúng **không phải số đo trên xe**. Chỉ khối "Kết quả thực tế" bạn dán vào mới là dữ liệu thật.
- Ghi chú trong tài liệu `Hướng dẫn JetRacer.docx` (ROS 1 Melodic, `slam.launch`, các topic `/scan /tf /odom`…) là ghi chép cũ của bạn, chưa kiểm chứng lại.

## Quy ước

| Ký hiệu | Nơi chạy |
|---|---|
| **[LAPTOP]** | Laptop Windows (Git Bash/PowerShell). Không có ROS. |
| **[JETSON-T1]** | Terminal 1 trong JupyterLab của Jetson (`http://<JETSON_IP>:8888`). Giữ cho `slam.launch` chạy. |
| **[JETSON-T2]** | Terminal 2 (mở mới) trong JupyterLab của Jetson. Mọi lệnh ROS khác chạy ở đây. |

Các lệnh dưới đây **chỉ đọc hoặc chỉ ghi file mới** trong `~/smartcity-f1`. Không lệnh nào phát lệnh lái. Không cài package.

---

## Bước 0 — [LAPTOP] Chuẩn bị file cần chép lên Jetson

Cần đúng 3 file, đều trong repo `D:\My-Project\Jetracer-FA26\tools\`:

- `probe_smartcity_topics.py`
- `record_run.py`
- `check_bag.py`

Kết quả mong đợi: bạn thấy 3 file đó. Không cần làm gì khác.

Kết quả thực tế:
```text

```

## Bước 1 — [JETSON-T2] Tạo thư mục làm việc và chép file lên

Chưa cần bật `slam.launch` ở bước này; mở một terminal JupyterLab bất kỳ.

```bash
mkdir -p ~/smartcity-f1
```

Trong khung file của JupyterLab, mở thư mục `smartcity-f1`, bấm nút **Upload** và chọn 3 file ở bước 0. Sau đó:

```bash
ls -l ~/smartcity-f1
```

Kết quả mong đợi: 3 file `.py`.

Kết quả thực tế:
```text

```

## Bước 2 — [JETSON-T2] Trạng thái an toàn trước khi bật ROS

1. Trong JupyterLab: **Kernel → Shut Down All Kernels**. Notebook Speed Track dùng `jetcam` và `jetracer` trực tiếp, sẽ tranh camera và PCA9685 với ROS.
2. Chạy:

```bash
pgrep -af roslaunch
```

Kết quả mong đợi: **không in gì**. Nếu có dòng `roslaunch`, dừng phiên cũ theo "Phần 2" của `Hướng dẫn JetRacer.docx` (Ctrl+C ở terminal cũ trước, chỉ `kill` khi cần).

```bash
date
```
```bash
df -h ~
```
```bash
free -m
```

Cần ghi lại: `date` có đúng ngày giờ thật không (Jetson không có đồng hồ pin có thể sai); dung lượng trống của `~`.

Kết quả thực tế:
```text

```

## Bước 3 — Bật LiDAR rồi khởi động ROS

1. Bật công tắc LiDAR, kiểm tra LiDAR quay, không kẹt, dây USB cắm chắc (theo tài liệu của bạn).
2. **[JETSON-T1]** chạy đúng như tài liệu của bạn và để nguyên:

```bash
cd ~/catkin_ws && source /opt/ros/melodic/setup.bash && source devel/setup.bash && roslaunch jetracer slam.launch
```

Kết quả mong đợi: terminal chạy liên tục, không thoát. Nếu báo `new node registered with same name` hoặc lỗi LiDAR/camera, dừng lại và gửi nguyên văn lỗi.

Kết quả thực tế (30 dòng cuối của T1 là đủ):
```text

```

`slam.launch` khởi động `/jetracer`, `/slam_gmapping`, `/rplidarNode`, `/gscam` theo ghi chép cũ của bạn. Trong lúc nó chạy, **không chạy notebook điều khiển hay ROS joystick** (hai chương trình cùng ghi xuống PCA9685, và `gscam` đang giữ camera).

## Bước 4 — [JETSON-T2] Kiểm tra môi trường và interpreter

Mở terminal mới. Mỗi lệnh chạy riêng; **lệnh nào lỗi vẫn là thông tin hữu ích**, đừng sửa.

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && echo "ROS_DISTRO=$ROS_DISTRO"
```
```bash
which rosbag rostopic rosnode
```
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

Cần biết: (a) distro; (b) interpreter nào đọc được `rosbag`, vì `tools/check_bag.py` phải chạy bằng đúng interpreter đó; (c) `python3` có `rospy` không, quyết định chương trình ra quyết định sau này có thể giao tiếp ROS bằng Python 3 hay không.

Kết quả mong đợi: `ROS_DISTRO=melodic` nếu ghi chép cũ còn đúng; các lệnh `import` có thể báo `ModuleNotFoundError` — không sao.

Kết quả thực tế:
```text

```

## Bước 5 — [JETSON-T2] Kiểm kê topic (F1.1)

```bash
cd ~/smartcity-f1 && python3 probe_smartcity_topics.py --output smartcity-topics-01.json
```
```bash
cat ~/smartcity-f1/smartcity-topics-01.json
```

Kết quả mong đợi: một file JSON liệt kê `name` và `type` của mọi topic hiện có, kèm `environment` và `limitations`. Topic không đọc được kiểu thì có `"type": null` và `error`, kèm cảnh báo ra màn hình. Nếu báo `ROS CLI unavailable` hoặc `Unable to communicate with master`, `slam.launch` ở T1 chưa chạy đúng hoặc chưa `source` ở T2; đó **không** có nghĩa LiDAR hay camera không tồn tại.

Nếu file đã tồn tại, đổi `-01` thành `-02`. Công cụ không ghi đè.

Kết quả thực tế (dán toàn bộ JSON):
```text

```

## Bước 6 — [JETSON-T2] Soi từng nguồn dữ liệu (chỉ đọc)

Mỗi lệnh `rostopic echo -n 1` chỉ đọc một message rồi thoát. Lệnh `rostopic hz`/`bw` chạy 10 giây rồi bị `timeout` ngắt (mã thoát 124 là bình thường).

**LiDAR**
```bash
rosnode list
```
```bash
rostopic info /scan
```
```bash
timeout 10 rostopic hz /scan
```
```bash
rostopic echo -n 1 /scan/header
```

**Odometry** (chỉ để biết ai phát `/odom`; thể lệ không xác nhận encoder hay IMU, nên chưa coi đây là cảm biến)
```bash
rostopic info /odom
```
```bash
rostopic echo -n 1 /odom/header
```

**Camera.** Tìm topic ảnh trong kết quả bước 5 (kiểu `sensor_msgs/Image` hoặc `sensor_msgs/CompressedImage`):
```bash
rostopic list | grep -i -E "image|camera|cam"
```
Gán tên topic camera tìm được vào biến (thay đúng tên; chỉ dùng cho terminal này):
```bash
CAM=/thay/bang/ten/topic/camera
```
```bash
rostopic info "$CAM"
```
```bash
timeout 10 rostopic hz "$CAM"
```
```bash
timeout 10 rostopic bw "$CAM"
```
```bash
rostopic echo -n 1 "$CAM/header"
```

Điều cần đọc từ `rostopic bw`: băng thông (MB/s). Ảnh thô 640×360 ở 30 fps có thể lên cỡ hàng chục MB/s; nếu vậy, một lượt chạy vài phút có thể chiếm nhiều GB và thẻ SD có thể ghi không kịp. Nếu có topic ảnh nén (`.../compressed`) thì ưu tiên ghi topic đó (chọn khi nào hợp lệ với BTC cần xác nhận).

**Lệnh lái**
```bash
rostopic info /cmd_vel
```
Cần biết `/cmd_vel` có node phát (publisher) khi không lái không, và node nào đang nghe.

Kết quả thực tế (dán nguyên văn từng lệnh):
```text

```

## Bước 7 — [JETSON-T2] Thử ghi mô phỏng (dry run, chưa ghi gì)

Dùng các topic **thật đã thấy ở bước 5–6**. Ví dụ dưới dùng tên theo ghi chép cũ; thay bằng tên đúng của bạn. Với topic lệnh như `/cmd_vel` không có publisher khi xe đứng yên, thêm `--allow-idle`.

```bash
cd ~/smartcity-f1 && python3 record_run.py --label dryrun --dry-run --topic /scan --topic /tf --topic /odom --topic "$CAM" --topic /cmd_vel --allow-idle /cmd_vel
```

Kết quả mong đợi: danh sách topic kèm kiểu và publisher, dung lượng trống, câu lệnh `rosbag record -O runs/dryrun_<UTC>.bag ...`, và dòng `DRY RUN: nothing recorded, no file created`. Nếu bị từ chối, thông báo liệt kê **mọi** vấn đề (ví dụ topic chưa có publisher). Không tạo file nào.

Kết quả thực tế:
```text

```

## Bước 8 — [JETSON-T2] Ghi thử 20 giây, xe đứng yên

Xe để yên trên mặt phẳng. LiDAR đang quay.

```bash
cd ~/smartcity-f1 && python3 record_run.py --label stationary --duration 20 --topic /scan --topic /tf --topic /odom --topic "$CAM" --topic /cmd_vel --allow-idle /cmd_vel
```
```bash
ls -lh ~/smartcity-f1/runs
```

Kết quả mong đợi: sau khoảng 20 giây `rosbag` tự dừng, in `Saved runs/stationary_<UTC>.bag`. Thư mục `runs` có 3 file cho lượt này: `.bag`, `.bag.meta.json` (lệnh, topic, publisher lúc bắt đầu), `.bag.end.json` (mã thoát, đã đóng bag hay chưa, kích thước).

Nếu bạn nhấn Ctrl+C sớm: nhấn **một lần** và chờ, đừng nhấn lần hai. Nếu còn file `.bag.active`, **đừng xóa**, gửi lại thông báo.

Ghi lại kích thước bag: đối chiếu với kết quả `rostopic bw` ở bước 6.

Kết quả thực tế:
```text

```

## Bước 9 — [JETSON-T2] Kiểm tra bag vừa ghi

Dùng interpreter đọc được `rosbag` ở bước 4 (thay `python` bằng `python3` nếu chỉ `python3` đọc được). Thay `<TEN_BAG>` bằng đúng tên file ở bước 8.

```bash
cd ~/smartcity-f1 && python check_bag.py runs/<TEN_BAG>.bag --topic /scan --topic /odom --topic "$CAM" --json-output runs/<TEN_BAG>.check.json
```

Kết quả mong đợi: với mỗi topic in số message, tần suất trung bình, phần bag nó phủ (coverage), khoảng trống lớn nhất, ba khoảng trống lớn nhất và vị trí của chúng; với topic có Header thì thêm số stamp bằng 0, số stamp lùi, danh sách `frame_id`, và chênh lệch "thời điểm ghi trừ stamp". Cuối báo cáo có `Window where all checked topics overlap`. Vì chưa nhập ngưỡng, báo cáo ghi rõ `No thresholds supplied: these are measurements, not a compliance result`.

Điều cần đọc kỹ:

- Topic nào `MISSING or EMPTY`.
- `coverage` thấp nghĩa là topic bắt đầu muộn hoặc dừng sớm so với phần còn lại.
- Gap lớn (nhiều lần chu kỳ bình thường) là dữ liệu đứt quãng.
- `zero stamps` > 0 là driver không điền mốc thời gian.
- `recorded minus stamp` lớn nghĩa là có độ trễ giữa lúc cảm biến chụp và lúc ghi, hoặc đồng hồ không khớp.

Mã thoát: 0 nếu không có lỗi với các kiểm tra đã đưa vào, 1 nếu có lỗi, 2 nếu không mở được bag. Nếu báo `Cannot import rosbag`, đổi interpreter.

Kết quả thực tế:
```text

```

## Bước 10 (tùy chọn) — lượt lái tay ngắn

Chỉ làm nếu bước 8 và 9 sạch. Mục đích: xem `/cmd_vel` có thật sự được ghi khi xe chạy hay không.

- Dùng **một** cách điều khiển như thường lệ của bạn. Không dùng notebook điều khiển trực tiếp cùng lúc với ROS teleop.
- Lưu ý cơ khí trong tài liệu của bạn: không bẻ lái kịch, không giữ servo bị kẹt.
- Nếu điều khiển bằng thư viện `jetracer` trong notebook thì lệnh lái **không đi qua `/cmd_vel`**, nên bag sẽ không có lệnh lái. Đây là điều cần biết cho thiết kế sau, không phải lỗi công cụ.

Ghi 30 giây trong khi lái:
```bash
cd ~/smartcity-f1 && python3 record_run.py --label driven --duration 30 --topic /scan --topic /tf --topic /odom --topic "$CAM" --topic /cmd_vel --allow-idle /cmd_vel
```
Rồi kiểm tra như bước 9 với tên bag mới, thêm `--topic /cmd_vel`.

Kết quả thực tế (hoặc ghi "không làm"):
```text

```

## Bước 11 — Dọn dẹp và lấy dữ liệu về

1. **[JETSON-T1]** nhấn Ctrl+C một lần để dừng `slam.launch`.
2. Trong JupyterLab, tải về laptop (chuột phải → Download) các file **nhỏ**: `smartcity-topics-01.json`, `*.meta.json`, `*.end.json`, `*.check.json`.
3. File `.bag` cũng nên tải về laptop để sao lưu: BTC có quyền khôi phục xe về trạng thái gốc bất cứ lúc nào (mục 7.2). Nhưng đừng gửi bag cho Claude; gửi các file JSON và đoạn văn bản bạn đã dán ở trên.
4. Tắt Jetson bằng `sudo poweroff` theo tài liệu của bạn.

## Gửi lại cho Claude

| Cần gửi | Lấy từ |
|---|---|
| Nội dung `smartcity-topics-01.json` | Bước 5 |
| Output các lệnh ở bước 4 (kể cả lệnh báo lỗi) | Bước 4 |
| Output `rosnode list`, `rostopic info` (`/scan`, `/odom`, camera, `/cmd_vel`), `rostopic hz`, `rostopic bw` | Bước 6 |
| Output dry run | Bước 7 |
| Output bước 8 và nội dung `*.meta.json`, `*.end.json` | Bước 8 |
| Báo cáo `check_bag` (văn bản và `*.check.json`) | Bước 9 |
| Nếu làm bước 10: báo cáo tương tự | Bước 10 |
| Bất kỳ lỗi nào, nguyên văn, kèm ghi rõ đang ở T1 hay T2 | mọi bước |

## Còn chưa biết sau buổi này

- Định dạng log và ngưỡng của BTC (Technical Guideline).
- BTC có cấp launch file/package riêng cho ngày thi hay vẫn dùng bộ `jetracer` hiện tại.
- Log của khối ra quyết định (mục 8.6e ii): cần pipeline Smart City và kết quả bước 4 (`python3` có `rospy` không).
- Camera đi qua `gscam` (ROS) hay `jetcam` (notebook): chỉ một nơi mở được camera cùng lúc.
- Việc ghi ảnh nén thay cho ảnh thô có được BTC chấp nhận không.

## Phụ lục — công cụ và kiểm thử trên laptop

| File | Việc làm |
|---|---|
| `tools/probe_smartcity_topics.py` | Liệt kê tên và kiểu topic. Chỉ đọc. |
| `tools/record_run.py` | Bọc `rosbag record`: kiểm tra topic có publisher, không ghi đè, kiểm tra dung lượng trống, sinh file `.meta.json` và `.end.json`. Không phát lệnh lái. Chạy bằng `python3` (3.6). |
| `tools/check_bag.py` | Đọc bag, báo số message, tần suất, khoảng trống, coverage, độ lệch stamp. Chạy được bằng Python 2.7 hoặc 3 (chưa thử trên Python 2.7 thật). |
| `runtime/decision_log.py` | Khung ghi JSON-lines cho quyết định lái kèm stamp đầu vào. Chưa có nơi nào gọi. Không dùng trong buổi này. |

Kiểm thử trên laptop (dữ liệu giả, không cần ROS):
```bash
python -m pytest tests/test_smartcity_topic_inventory.py tests/test_smartcity_record_run.py tests/test_smartcity_check_bag.py tests/test_decision_log.py -q
```
Kết quả đã chạy tối 09/12/2026: **53 passed**. Đây là kiểm thử giả lập; chưa có bất kỳ thứ gì được chạy trên xe.
