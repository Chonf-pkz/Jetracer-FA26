# Bàn giao công việc ngày 16/12/2026

Viết tối 15/12 cho người (hoặc phiên làm việc AI) tiếp tục ngày 16/12. Người giao đang không kịp làm. Đọc hết file này trước khi bật xe, mất khoảng 10 phút.

**Đọc trước, theo thứ tự:** [CLAUDE.md](../CLAUDE.md), rồi file này, rồi [bat-dau.md](bat-dau.md) (lệnh bật máy), rồi [smartcity-nhat-ky-chay.md](smartcity-nhat-ky-chay.md) (số đo từng lượt). Bối cảnh thể lệ và xe: [smartcity-project-context.md](smartcity-project-context.md).

## 1. Tình hình trong 8 dòng

- **Cuộc thi:** Smart City, chung kết **26/12/2026** (người dùng báo 25/12; thể lệ ghi 27/12). Technical Paper hạn **20/12 23:59**. Shared Lab (dùng xe luyện tập, sa bàn thật) đến **24/12** theo người dùng báo 15/12 (thể lệ ghi 19/12, hỏi lại BTC nếu cần).
- **Xe:** `jetracer-5`, Jetson Nano, ROS 1 Melodic. Chỉ **một** sa bàn vật lý, ở lab. Ngày thi BTC tự đặt biển báo và vật cản, mã nguồn bị niêm phong.
- **Đang làm:** F1 (ghi log vận hành thể hiện camera và LiDAR liên tục, đi vào khối ra quyết định, khớp hành vi xe, mục 8.6e của thể lệ) và tăng tốc độ xe (thi có tính thời gian).
- **Xe hiện tự lái được** bằng `tools/decision_node.py --gap --drive`: chỉ dùng LiDAR, đi thẳng, né vật cản, dừng khi quá gần. **Chưa** bám làn, **chưa** rẽ theo ý ở ngã tư, **chưa** lùi, camera **chưa** vào quyết định.
- **F1:** phần ghi bag và đối chiếu log đã chạy trên xe thật và đạt. Còn thiếu: camera vào khối quyết định, định dạng log chưa đối chiếu Technical Guideline của BTC (người dùng chưa có tài liệu này).
- **Tốc độ:** 0,15 m/s và 0,20 m/s đã đo bằng thước, khớp lệnh. Chưa đo phanh. Chưa thử nhanh hơn 0,20.
- **Code mới chưa commit** (xem mục 7). Người dùng chưa yêu cầu commit.
- **Chưa có người bám làn:** đây là việc lớn nhất để xe đi hết sa bàn, nhưng chưa bắt đầu.

## 2. Đã xác minh gì, bằng cách nào

| Điều | Mức | Số liệu |
|---|---|---|
| LiDAR `/scan` 8,0 Hz, camera `/csi_cam_0/image_raw` 20,0 Hz ghi liên tục 90 s | **trên xe** (`check_bag.py`, 15/12) | phủ 99,7% và 100% |
| Mỗi quyết định gắn với tem thời gian một scan; log của node giống hệt quyết định trong bag | **trên xe, đối chiếu ở laptop** (`check_decisions.py`) | 475/475 giống, 473 khớp scan, 2 quyết định không có scan (dừng `no_scan`) |
| Xe tự lái né vật cản trước, trái, phải trên sa bàn See & Sense | **trên xe**, người chạy báo + log | lượt 15/12: 60 s, không dừng, qua đoạn hẹp |
| Xe chạy thẳng, tốc độ thật = lệnh ở 0,15 và 0,20 m/s | **trên xe**, thước + log, mỗi mức **một lượt** | 2,97 m trong 19,7 s (0,15); 2,38 m trong 11,9 s (0,20, thước báo bằng số theo lệnh) |
| `/odom_raw` đọc thấp khoảng 1/3 so với thực | **trên xe**, hai lượt | 0,10 m/s khi thật 0,15. **Không dùng `/odom_raw` để tính tốc độ.** |
| Node từng ngưng 0,6–0,8 s khi ghi bag; ghi log ở luồng nền cho ngưng tối đa 0,28 s | **trên xe**, một lượt mỗi loại | cần thêm lượt để chắc |
| Bộ ghi bag tự bị trễ tới 0,6 s lúc ghi camera | **trên xe**, một lượt (giây 18 của bag) | chưa biết nguyên nhân |
| Logic `gap_follow`, `summarize_run`, `bag_speed`, log luồng nền, các test | **chỉ giả lập** | 138 test passed |
| Xe có coi thân nó là vật cản không | **chưa xác minh** | suy ra từ bag cũ, chưa thử ở chỗ trống |
| Hướng trái/phải của LiDAR | **chưa xác minh hệ thống** | từng có lượt rẽ trái dù chặn trái, chưa giải thích |
| Bề ngang xe, độ lệch LiDAR, độ cao mặt quét | **chưa đo** (số trong config là giả định) | `car_half_width_m` 0,1 |
| LiDAR đến mũi xe và đuôi xe | **đã đo 17/12 bằng LiDAR** (`tools/measure_clearance.py`), sai số cỡ ±0,03 m | `car_front_m` 0,13 (trung bình 0,103 và 0,157); `car_rear_m` 0,157 (một lần đo, đưa qua `--car-rear-m`) |
| Phanh: xe trôi thêm bao xa sau lệnh dừng | **chưa đo** | bài đo ở bước 3 của mục 4 |

## 3. Quy tắc không được phá

- Trả lời tiếng Việt. Luôn tách "đã xác minh trên xe", "kiểm thử giả lập", "chưa xác minh".
- **Không commit** khi người dùng chưa yêu cầu. Không bịa topic, số đo, kết quả.
- Không đổi pipeline Speed Track hay notebook đang chạy. Không phát lệnh motor/servo từ công cụ ghi dữ liệu (`record_run.py`).
- Chạy lệnh ROS **trên xe**, không trên laptop Windows. Xe có `python` 2.7 (chạy `decision_node.py`) và `python3` 3.6 (chạy `record_run.py`). `python3` không import được `rospy`.
- **Mật khẩu SSH và Jupyter của xe do người dùng nhập.** Không ghi vào repo, không đoán, không nhờ AI nhập.
- Xe tự lái: **luôn có người đứng cạnh**, tay sẵn sàng Ctrl+C hoặc nhấc xe. Node tự dừng xe sau `--duration`, mất LiDAR quá 0,5 s thì cũng dừng.
- Chạy xe lần đầu với mức bẻ lái hoặc tốc độ mới thì kê hổng bánh trước.

## 4. Việc cần làm, theo thứ tự

### Bước 0. Bật xe và đưa về trạng thái chuẩn

1. Làm theo [bat-dau.md](bat-dau.md): bật nguồn xe, bật công tắc LiDAR, mở JupyterLab `http://jetracer-5:8888`, **Shut Down All Kernels**, rồi mở notebook Smartcity hoặc chạy một phiên `slam.launch` ở tab 2. Phiên này mở cả camera và LiDAR trên xe-5.
2. Kiểm tra xe đã có code mới (trên xe):

```bash
ls ~/Dekisugi/smartcity-f1/runtime/gap_follow.py ~/Dekisugi/smartcity-f1/runtime/decision_log.py ~/Dekisugi/smartcity-f1/summarize_run.py ~/Dekisugi/smartcity-f1/smartcity_gap.json
```

Báo `No such file` thì chép bằng các lệnh `scp` ở mục "Tab 1: laptop" của bat-dau.md (PowerShell trên laptop).

3. **Xem tốc độ đang đặt trên xe.** Cuối ngày 15/12 file `~/Dekisugi/smartcity-f1/smartcity_gap.json` trên xe có thể đã bị sửa bằng `sed` (0,20 hoặc 0,16). Bản trong repo là 0,15 / 0,12.

```bash
grep speed ~/Dekisugi/smartcity-f1/smartcity_gap.json
```

Muốn về chuẩn 0,15 / 0,12 trước khi làm gì khác:

```bash
cd ~/Dekisugi/smartcity-f1 && sed -i 's/"cruise_speed": [0-9.]*/"cruise_speed": 0.15/; s/"slow_speed": [0-9.]*/"slow_speed": 0.12/' smartcity_gap.json && grep speed smartcity_gap.json
```

**Mọi tab mới trên xe** phải bắt đầu bằng dòng này (các lệnh chạy bên dưới đã có sẵn dòng này ở đầu):

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/Dekisugi/smartcity-f1
```

### Bước 1. Đo xe bằng thước (5 phút, không cần chạy xe)

Ghi vào nhật ký: (a) **từ tâm LiDAR đến mũi xe** (điểm xa nhất phía trước, kể cả bộ phận nhô ra), (b) **bề ngang xe tính cả bánh**, (c) **LiDAR lệch bao nhiêu so với đường giữa xe và về bên nào**, (d) **độ cao mặt quét LiDAR so với sàn**. Điền (a) và nửa (b) vào `car_front_m` và `car_half_width_m` trong `configs/smartcity_gap.json` và `configs/smartcity_avoidance.json`, ghi nguồn số đo vào trường `provenance`, chép lên xe, chạy lại test.

### Bước 2. Thử xe có thấy thân nó không (2 phút)

Đặt xe ở chỗ **hoàn toàn trống**: không có gì trong 1,5 m phía trước và 1 m hai bên, không chạm xe. Chạy không lái:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/Dekisugi/smartcity-f1 && python decision_node.py --gap --duration 8 && python show_decisions.py --every 1000
```

Dòng "trong theo huong" phải gần như mọi hướng 2,00. Hướng nào thấp dù xung quanh trống là xe thấy thân mình: cần loại điểm thân xe ra khỏi vật cản (sửa `scan_points` trong `runtime/obstacle_avoidance.py`, dùng số đo ở bước 1). Dán kết quả vào nhật ký.

### Bước 3. Đo phanh và khoảng LiDAR đến mũi xe

Chi tiết và công thức ở mục "Đo phanh và khoảng từ LiDAR đến mũi xe" trong nhật ký. Tóm tắt: tấm chắn phẳng rộng khoảng 80 cm, cao hơn mặt quét, đặt **vuông góc, chắn kín ngang đường** (không chừa khe, nếu không xe sẽ né thay vì dừng), cách mũi xe khoảng 2 m. Đặt `cruise_speed` và `slow_speed` cùng 0,20:

```bash
cd ~/Dekisugi/smartcity-f1 && sed -i 's/"cruise_speed": [0-9.]*/"cruise_speed": 0.20/; s/"slow_speed": [0-9.]*/"slow_speed": 0.20/' smartcity_gap.json && grep speed smartcity_gap.json
```

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/Dekisugi/smartcity-f1 && python decision_node.py --gap --drive --duration 12 ; python show_decisions.py --every 1
```

Khi xe đứng yên đo bằng thước (a) mũi xe đến tấm chắn và (b) tâm LiDAR đến tấm chắn. Khi đó LiDAR đến mũi xe = (b) − (a). Quãng trôi sau lệnh dừng = (`free` ở bản ghi `stop` đầu tiên + 0,15) − (b). Ghi cả hai vào nhật ký. Xong đặt `slow_speed` về 0,16 (hoặc 0,12 nếu quay về chuẩn).

### Bước 4. Tăng tốc từng nấc (việc chính ngày mai)

Chỉ làm khi Bước 3 xong. Mỗi nấc:

1. Đặt tốc độ mới, ví dụ nấc 0,25 m/s với chạy chậm 0,20:

```bash
cd ~/Dekisugi/smartcity-f1 && sed -i 's/"cruise_speed": [0-9.]*/"cruise_speed": 0.25/; s/"slow_speed": [0-9.]*/"slow_speed": 0.20/' smartcity_gap.json && grep speed smartcity_gap.json
```

2. **Kiểm tra bằng thước, chạy thẳng** trên đoạn thoáng khoảng 5 m của sa bàn (lối bên chặn, phía trước thoáng ít nhất quãng cần đo cộng 1 m), mũi xe sát vạch đầu, để xe tự dừng sau 12 s, rồi đo quãng mũi xe đi. Mong đợi: tốc độ × 12 s (nấc 0,25 là 3,0 m). Thước thấp hơn nhiều nghĩa là động cơ không theo kịp lệnh, **dừng lại báo người dùng**.

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/Dekisugi/smartcity-f1 && python decision_node.py --gap --drive --duration 12 ; python summarize_run.py
```

3. **Chạy 60 s trên sa bàn có vật cản** và xem `summarize_run.py`. Chỉ sang nấc tiếp khi nấc hiện tại: **không dừng nào, không đâm, ngưng giữa hai quyết định dưới 0,3 s, đổi trạng thái mỗi phút không tăng so với nấc trước.**
4. Ghi từng nấc vào nhật ký (bảng các lượt và mục riêng), kể cả lượt thất bại.

Nấc đề nghị: 0,15, 0,20 (xong), 0,25, 0,30. Không vượt 0,30 khi chưa có số phanh. Nếu muốn nhanh hơn nữa hoặc xe phản ứng chậm, xem việc cải thiện số 5 và 7 trong nhật ký (chống rung lái ở ngưỡng, giới hạn hướng rẽ ±45°).

### Bước 5. Chốt F1 còn lại

- **Làm lại một lượt ghi bag có camera ở tốc độ mới** (mục "Chốt F1 khi xe tự lái" trong bat-dau.md: node `--countdown 30` ở tab 4, bộ ghi `nice -n 15 python3 record_run.py ... --preset smartcity_record_jetracer5_decision.json` ở tab 5 ngay sau). Đạt khi `summarize_run.py` báo ngưng dưới 0,3 s và 0 lần dừng, `check_bag.py` cho camera ~20 Hz, LiDAR ~8 Hz. Kéo bag và log về laptop, chạy `check_decisions.py`.
- **Camera vào khối quyết định** (8.6e): hiện quyết định chỉ dùng LiDAR. Cần thiết kế, chưa làm. Phụ thuộc việc bám làn bằng camera.
- **Technical Guideline** của BTC: hỏi để biết định dạng log và tham số được chỉnh khi thi.
- Bộ ghi bag trễ tới 0,6 s (giây 18 của bag f1drive3): chưa rõ nguyên nhân, ghi nhận, ưu tiên thấp.

### Bước 6. Việc chưa bắt đầu nhưng quyết định kết quả

- **Bám làn bằng camera và rẽ đúng hướng ở ngã tư.** Không có nó xe không đi hết sa bàn. Model Speed Track học trên sa bàn khác và chạy ngoài ROS, chưa chắc dùng lại được. Có thể cần thu ảnh trên sa bàn Smart City: dùng bộ ghi có camera (`smartcity_record_jetracer5.json`), ảnh thô khoảng 18,6 MB mỗi giây, nhớ kiểm dung lượng bằng `df -h ~`.
- **Technical Paper** hạn 20/12 23:59. Cần bag, log, mã và video. Chưa bắt đầu.

## 5. Số quan trọng

| Thông số | Giá trị | Mức |
|---|---|---|
| `/scan` | 8,0 Hz, trễ ghi trừ tem thời gian 0,12–0,13 s (trung vị) | đo trên xe |
| Camera | 20,0 Hz, 640×480 | đo trên xe |
| Quyết định | khoảng 8 Hz (mỗi scan một quyết định) | đo trên xe |
| Tốc độ thật | = lệnh ở 0,15 và 0,20 m/s (thước) | đo trên xe, mỗi mức một lượt |
| Cấu hình gap (repo) | ga 0,15 / 0,12; dừng dưới 0,2 m; chậm dưới 0,9 m; chọn hướng trống cần ≥ 0,6 m; bẻ lái tối đa 0,6; hướng ±90°, bước 5° | giá trị khởi đầu, chưa tối ưu |
| Số **giả định**, chưa đo | `car_half_width_m` 0,1; `safety_margin_m` 0,03; `lidar_yaw_deg` 180 (từ `/tf` của xe, đừng đổi thành 0) | chưa xác minh |
| Đường trên sa bàn See & Sense | khoảng 70 cm rộng, đoạn thẳng dài khoảng 5 m | ước từ log và người chạy báo, chưa đo |
| Sa bàn thi | Decide (6 ô, 2 hàng 3 cột); sa bàn đang test là See & Sense (4 ô) | từ hình trong thể lệ |

## 6. Cách đọc kết quả, công cụ có sẵn

| Cần gì | Chạy ở đâu | Lệnh |
|---|---|---|
| Tóm tắt một lượt (thời gian, dừng, đổi trạng thái, ngưng, tốc độ theo lệnh) | xe | `cd ~/Dekisugi/smartcity-f1 && python summarize_run.py` (nhiều log thì có bảng so sánh) |
| Xem xe quyết định gì từng lúc, kèm khoảng trống theo hướng | xe | `python show_decisions.py --every 1` |
| Kiểm bag ghi đủ chưa | xe | `python check_bag.py <bag> --topic /scan --topic /csi_cam_0/image_raw --topic /smartcity/decision --topic /cmd_vel` |
| Đối chiếu quyết định với bag | laptop | `.venv\Scripts\python.exe tools\check_decisions.py <bag> --log-dir D:\JetRacer-bags` |
| Xem lại bag bằng trang HTML | laptop | `tools\replay_bag.py` (mục "Chốt F1" trong bat-dau.md) |
| Chạy toàn bộ test | laptop | `.venv\Scripts\python.exe -m pytest tests/test_smartcity_*.py tests/test_decision_log.py -q` |

Cách đọc `show_decisions`: dòng "trong theo huong" là khoảng trống từng hướng, số dương là bên trái xe (đứng sau xe nhìn tới). `forward` là đi thẳng, `avoid_left`/`avoid_right` là rẽ về phía có khoảng trống, `slow` là hết đường tốt hơn hướng thẳng, `stop` là quá gần (`obstacle_too_close`) hoặc mất LiDAR (`no_scan`).

## 7. Code chưa commit (15/12 tối)

Không commit nếu người dùng chưa nói. Đã sửa: `CLAUDE.md`, `docs/bat-dau.md`, `docs/smartcity-project-context.md`, `runtime/decision_log.py` (ghi log luồng nền), `runtime/gap_follow.py`, `tools/decision_node.py` (`--gap`, `--countdown`), `tools/show_decisions.py`, và các test tương ứng.

Mới: `docs/smartcity-nhat-ky-chay.md`, `docs/ban-giao-16-12.md` (file này), `tools/summarize_run.py`, `tools/bag_speed.py`, `configs/smartcity_record_jetracer5_speed.json`, `tests/test_smartcity_summarize_run.py`, `tests/test_smartcity_bag_speed.py`.

Bag và log thật nằm ở `D:\JetRacer-bags\` (laptop, ngoài repo) và `~/Dekisugi/smartcity-f1/runs/`, `~/Dekisugi/smartcity-f1/logs/` trên xe. **BTC có thể khôi phục xe bất cứ lúc nào**, nên kéo bag và log mới về laptop sau mỗi buổi:

```powershell
scp "jetson@jetracer-5:~/Dekisugi/smartcity-f1/runs/*" D:\JetRacer-bags\
```

```powershell
scp "jetson@jetracer-5:~/Dekisugi/smartcity-f1/logs/*" D:\JetRacer-bags\
```

## 8. Khi gặp sự cố

| Hiện tượng | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| `Unable to communicate with master` | Chưa chạy tab 2 (`slam.launch`) hoặc thiếu dòng `export ROS_MASTER_URI=...` | Chạy tab 2; mọi tab mới phải bắt đầu bằng dòng `source ... export ...` ở Bước 0 |
| Node báo `stop no_scan` ngay | `slam.launch` không phát `/scan` | Kiểm `rostopic hz /scan` (khoảng 8 Hz), khởi động lại tab 2 |
| `Refused: --drive needs --duration ...` | Xe đang chạy bản node cũ giới hạn 30 s | Chép `tools/decision_node.py` lên xe (Bước 0) |
| Chạy lệnh của xe trên PowerShell laptop | Lệnh `ls ~/...`, `source ...` chỉ chạy trên xe | Dán vào terminal có dấu nhắc `jetson@jetracer-5` |
| Xe đứng yên với `obstacle_too_close` khi xung quanh trống | Nghi xe thấy thân mình | Làm Bước 2 |
| Xe không né mà dừng ở tấm chắn có khe | Khe hở hoặc tường bên ngoài tầm quét | Bịt kín khe, chạy lại |
| Ghi bag mà node ngưng | Ổ đĩa bận | Dùng bản `decision_log.py` luồng nền; chạy bộ ghi với `nice -n 15` |
| `Exception in thread /scan ... AttributeError` sau dòng `Stopped.` | Cảnh báo lúc rospy thoát | Bỏ qua. Kiểm log bằng `summarize_run.py` |
