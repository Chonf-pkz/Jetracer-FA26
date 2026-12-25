# Ngữ cảnh dự án JetRacer FA26 — Smart City (cập nhật 16/12/2026)


Mở máy để làm tiếp: [bat-dau.md](bat-dau.md).

**Cách đọc:** mục nào ghi "đã xác minh" nghĩa là có file bằng chứng trong repo hoặc đo trên xe. Mục ghi "chưa xác minh" hoặc "suy luận" thì chưa chắc. Nguồn chính của thể lệ là file `C:\Users\ASUS\Downloads\Thể_lệ_JetRacer_FA2026.docx` (ngoài repo); ghi chú vận hành xe cũ của người dùng là `C:\Users\ASUS\Downloads\Hướng dẫn JetRacer.docx` (ngoài repo, chưa kiểm chứng lại).

## 1. Cuộc thi

**Jetson AI Racer Challenge – Fall 2026** (FPT University, TP.HCM; FIT, AiTA Lab, CLB FARPC). Đội 1–3 người. Người dùng đứng top 4 Speed Track ở Vòng loại (hạng chính xác chưa ghi; điểm thưởng chỉ dành cho hạng 1–3) và đã vào Chung kết.

| Mốc | Ngày |
|---|---|
| Vòng loại Speed Track (đã xong) | 29/11/2026 |
| Shared Lab đợt 2 (dùng xe luyện tập, ca tối đa 2 giờ) | 30/11 – 19/12/2026 theo thể lệ; người dùng báo 15/12 là đến 24/12/2026 |
| Workshop 3: Sensor Fusion và ra quyết định (Smart City) | 09/12/2026 |
| Hạn nộp Technical Paper (kèm video, mã nguồn, log vận hành) | 20/12/2026 23:59 |
| **Chung kết Smart City, Oral Defense, trao giải** | **26/12/2026** (người dùng báo 25/12; thể lệ ghi 27/12) |

Thể lệ này chỉ là văn bản khung. Quy định chi tiết (công thức điểm, lỗi trừ điểm, checkpoint, giới hạn thời gian, kịch bản, định dạng log, danh mục tham số được chỉnh) nằm trong **Technical Guideline của Vòng chung kết**. **Người dùng chưa có tài liệu đó** tại thời điểm viết. Đây là thông tin quan trọng nhất còn thiếu.

### Cơ cấu điểm chung cuộc (thang 100 + thưởng)

0,70 × điểm Smart City + 0,20 × Technical Paper + 0,10 × Oral Defense, rồi cộng điểm thưởng Speed Track (hạng 1/2/3 được 10/7/5, ngoài thang 100).

| Bài | Điểm | Cảm biến chủ đạo | Chi tiết điểm |
|---|---|---|---|
| 1 – SEE | 35 | Camera | Bám làn và đúng thứ tự điểm dừng 12; biển báo 13 (STOP, giới hạn tốc độ, rẽ trái, rẽ phải, đi thẳng, cấm đi ngược chiều, người đi bộ); đèn tín hiệu 6; dừng đúng vạch 4. Vượt đèn đỏ hủy toàn bộ lượt chạy. |
| 2 – SENSE | 35 | LiDAR | Vật cản tĩnh công bố trước 8; nhiều vật cản đồng thời 8; vật cản vị trí không công bố trước 9; khu thiếu sáng, hành lang hẹp 5; vật cản thấp dưới mặt phẳng quét LiDAR 5. |
| 3 – DECIDE | 30 | Camera và LiDAR (bắt buộc cả hai) | Nút giao xung đột (biển bắt rẽ trái nhưng làn trái bị chặn hoàn toàn) 15; dừng đỗ tại ô quy định 15. |

**Thay đổi luật, Huy báo ngày 25/12/2026:** BTC bỏ yêu cầu đi trong làn phải, kể cả trên đường có vạch vàng. Xe được chạy giữa đường và lấn vạch vàng. Chưa có văn bản của BTC trong repo.

Điều kiện đỗ: toàn bộ thân xe trong vạch, dừng hẳn ≥ 3 giây, sai số so với tâm ô ≤ 10 cm, lệch hướng ≤ 15°, số lần chỉnh hướng ≤ 3. Chỉ làm Bài 1 và 2 thì tối đa 70/100.

Quy tắc dễ bị bỏ sót:
- Phiên A (Bài 1 + 2, một lượt chạy chung) 2 lượt, mỗi lượt ≤ 4 phút. Phiên B (Bài 3) 2 lượt, mỗi lượt ≤ 5 phút. Điểm mỗi bài = 0,6 × lượt cao + 0,4 × lượt thấp. (Thể lệ nói hai phiên chạy song song trên hai sa bàn; vì BTC xác nhận chỉ có một sa bàn, lịch thực tế chưa rõ.)
- Bốc thăm kịch bản 5 phút trước mỗi lượt (≥ 4 kịch bản độ khó tương đương; hai lượt dùng hai kịch bản khác nhau). 3 phút chuẩn bị tại vạch xuất phát.
- **Mã nguồn và trọng số bị niêm phong** sau khi kiểm tra thiết bị. Trong thời gian chuẩn bị chỉ được chỉnh các tham số trong danh mục BTC cho phép. Mục đích ghi rõ: chống lập trình cứng theo một bố trí sa bàn cố định (mục 8.6d, 8.11c).
- Lượt thi phải tự động; can thiệp thủ công kết thúc lượt, chấm theo phần đã xong.
- **Log vận hành (mục 8.6e):** nộp "rosbag hoặc định dạng tương đương". Phần thi có cảm biến bắt buộc **không được tính điểm nếu log không thể hiện cảm biến đó**. Log hợp lệ phải thể hiện (i) luồng dữ liệu của cảm biến liên tục về tần suất và mốc thời gian suốt lượt chạy, (ii) dữ liệu được đưa vào pipeline xử lý/ra quyết định (qua log của khối xử lý, không chỉ ghi thụ động), (iii) mốc thời gian khớp hành vi xe. Tổ kỹ thuật kiểm tra khả năng ghi log trước lượt đầu (8.11b) và đội phải bàn giao log ngay sau mỗi lượt; không bàn giao thì coi như không có (8.11g).
- Technical Paper 6–8 trang (IEEE rút gọn), đề mục bắt buộc Introduction, Related Work, Method, Experimental Setup, Results, Discussion, Limitation, References. Oral Defense 6 phút trình bày + 6 phút hỏi đáp.
- Tie-break: điểm Smart City, rồi Bài 3, Technical Paper, Oral Defense, hạng Speed Track, số lỗi, thời gian Bài 3.

### Shared Lab và thiết bị

4 JetRacer chính và 2 xe dự phòng có cấu hình tương đương (cùng Jetson Nano, camera IMX219 160°, LiDAR 2D cùng loại, servo, pin, **cùng phiên bản OS/ROS**). BTC có quyền khôi phục xe về trạng thái gốc bất cứ lúc nào; dữ liệu không sao lưu sẽ mất. Phải tuân thủ quy định cài package, không đổi phần cứng. Chưa rõ xe thi ngày 27/12 là xe nào.

## 2. Sa bàn thi (đã xác nhận với người dùng)

- **Chỉ có một sa bàn vật lý.** Người dùng nói tài liệu cũ có lỗi khi nhắc cấu hình A/B (hai sa bàn song song) và BTC đã xác nhận chỉ dùng một. Đừng suy ra có hai sa bàn.
- Hình dạng (từ sơ đồ trong thể lệ, chú thích "Hình 2. Sơ đồ sa bàn Smart City Decide"): đường dạng lưới quanh sáu khối chữ nhật xếp ba cột × hai hàng. Sơ đồ chỉ minh họa, **không có kích thước, tỉ lệ hay tọa độ**. Đường **hai chiều**.
- BTC bố trí biển báo và vật cản trong ngày thi (loại biển được công bố trước). Khi luyện tập, đội tự bố trí được.
- Chưa xác nhận: các yếu tố riêng của Bài 3 (khu thiếu sáng, nút giao xung đột, ô đỗ) nằm ở đâu trên sa bàn duy nhất này. Thể lệ có hai hình đều đánh số "Hình 2" (một "Decide", một "See & Sense"); mới chỉ xem hình Decide.

## 3. Xe và phần mềm trên xe

Đã xác minh trên xe `jetracer-5` ngày 10/12/2026 (xem `benchmark/smartcity-f1/jetracer-5-20261210T093028Z/`):

| Thành phần | Chi tiết |
|---|---|
| Hệ thống | Jetson Nano, **ROS 1 Melodic** (1.14.13), `catkin_ws` với gói `jetracer_ros`, đồng hồ đúng giờ. Python hệ thống 3.6 chỉ suy ra từ đường dẫn `python3.6` trong notebook và ghi chú cũ, **chưa đo** |
| LiDAR | `/scan` (`sensor_msgs/LaserScan`), node `/rplidarNode`, frame `laser_frame`, **8,04 Hz** |
| Camera | `/csi_cam_0/image_raw` (`sensor_msgs/Image`), node `/csi_cam_0` (gscam), 640×480, **20,0 Hz**, frame `/csi_cam_0_link`. Bật bằng `csi_camera.launch` riêng (gscam trong `slam.launch` không chạy được ở lượt này). Ảnh thô ≈ **18,6 MB/s** |
| Odometry | `/odom` (`nav_msgs/Odometry`, node `/odom_ekf_node`) 23,5 Hz. **Nghi ngờ** xem mục 6 |
| Lệnh lái | `/cmd_vel` (`geometry_msgs/Twist`); node `/jetracer` nghe, không ai phát khi xe đứng yên |
| Khác (chỉ biết là tồn tại) | `/imu`, `/odom_raw`, `/odom_combined`, `/motor/lset|rset|lvel|rvel` (Int32), `/tf`, `/tf_static`. Nguồn vật lý của IMU/encoder **chưa xác minh**; thể lệ không nhắc hai cảm biến này |

Theo ghi chú cũ của người dùng (chưa kiểm chứng): Waveshare JetRacer ROS AI Kit, RPLIDAR A1, PCA9685, lái Ackermann qua servo. Lệnh khởi động: `roslaunch jetracer slam.launch` (SLAM gmapping). **Cảnh báo cơ khí trong ghi chú cũ:** dải PWM servo an toàn là 600–2400 µs; mở tới 500–2500 có thể kẹt cơ khí, sụt áp. Notebook Speed Track hiện đặt 500–2500 (`generate_notebook.py`, dòng khoảng 217). Cần cân nhắc trước khi chạy lái thật.

**Hai cách chạy xe không dùng chung được:**
- Speed Track: `generate_notebook.py` dùng `jetcam.csi_camera.CSICamera` và `jetracer.nvidia_racecar.NvidiaRacecar` trực tiếp (không qua ROS), xuất `live_inference.ipynb`.
- ROS: `gscam` giữ camera, node `/jetracer` ghi PCA9685 theo `/cmd_vel`.
Chỉ một bên mở camera và ghi motor cùng lúc. Lệnh lái từ notebook **không đi qua `/cmd_vel`** nên không vào bag.

Chạy lệnh ROS trên **Jetson** (terminal JupyterLab `http://<JETSON_IP>:8888`) hoặc VM Ubuntu đã đặt `ROS_MASTER_URI`; không chạy trên laptop Windows (không có ROS).

## 4. Việc đã làm trước Smart City (Speed Track)

Repo chủ yếu phục vụ Speed Track: ba mô hình bám làn (PilotNet, MobileNetV3-Small, lane segmentation + hình học), train trên PC, export ONNX, runtime cho Nano, notebook điều khiển và benchmark từng lượt, bộ điều khiển ga thích nghi, học throttle trên xe, hiệu chỉnh pitch/roll bằng bàn cờ. Chi tiết ở `README.md`, `docs/benchmark-protocol.md`, `docs/model-contract.md`. Không có encoder: ga là lệnh chuẩn hóa, không phải tốc độ đo. Smart City chưa có pipeline nhận biển báo, đèn, vật cản hay hợp nhất cảm biến.

## 5. Kế hoạch F1–F4 (mục tiêu dài hạn do người dùng đặt)

Đánh giá của trợ lý (không phải thể lệ): điểm chấm trực tiếp là các lượt chạy, log, paper và Oral Defense. F2–F4 là công cụ hỗ trợ, không được chấm riêng. Với thời gian còn lại (Shared Lab hết 24/12 theo người dùng báo 15/12, thể lệ ghi 19/12), F1 và đường ra quyết định bằng camera + LiDAR quan trọng hơn bản đồ 3D, RL hay mô phỏng.

### F1 — Ghi và phát lại dữ liệu

| Phần | Trạng thái |
|---|---|
| F1.1 Kiểm kê nguồn dữ liệu | **Xong về cơ bản** (mục 3). Công cụ: `tools/probe_smartcity_topics.py` |
| F1.2 Ghi một lượt chạy | **Xong, đã xác minh trên xe (13/12).** Lượt 240 s (xe đứng yên): camera 20,00 Hz, LiDAR 8,06 Hz, không đứt quãng, 4,45 GB. Lượt `drive2` 45 s (bánh kê hổng): camera + LiDAR + `/cmd_vel` (91 message) + motor trong cùng một bag |
| F1.3 Phát lại trên laptop | **Xong, chạy trên bag thật.** `tools/replay_bag.py`. Đã sửa lỗi chỉ đọc một publisher của mỗi topic (làm mất 90/91 lệnh lái của `drive2`), có test hồi quy |
| Log quyết định | Có node chạy bóng `tools/decision_node.py` (ghi log, phát `/smartcity/decision`, không phát lệnh lái) và `tools/check_decisions.py`. Đã chạy trên xe 14/12 (Python 2.7). 15/12: một lượt xe tự lái có ghi bag (camera, LiDAR, quyết định, `/cmd_vel`), `check_decisions.py` trên laptop khớp 475/475 quyết định với log của node, 473 khớp một scan trong bag, 2 quyết định không có scan (dừng `no_scan`). Còn thiếu: camera chưa vào quyết định; định dạng log chưa đối chiếu Technical Guideline |

Notebook `smartcity_lidar.ipynb` dùng một phiên `slam.launch` cho camera, LiDAR và motor. `check_decisions.py --log-dir` tìm đúng log theo toàn bộ nội dung quyết định trong bag, báo lỗi khi cặp bị lệch, thiếu hoặc trùng. Đã chạy lại trên PC với hai bag thật, khớp lần lượt 475/475 và 482/482 quyết định.

Các việc chưa xong của F1:
1. Khối ra quyết định (8.6e ii): phần ghi và đối chiếu bag đã chạy trên xe 15/12 (mục "Chốt F1 khi xe tự lái" trong `docs/bat-dau.md`). Camera chưa đi vào quyết định, và node còn ngưng 0,6–0,8 s khi ghi bag.
2. Định dạng log chính thức: chờ Technical Guideline của BTC.
3. Chưa đối chiếu lệnh lái với chuyển động thật trên sàn (mới thử khi kê hổng bánh).
4. ~~`/tf_static` chưa ghi~~ Đóng (14/12): không node nào phát `/tf_static`; các transform tĩnh (`laser_frame`, `base_imu_link`) có trong `/tf` của bag `drive2` và `camcheck`.

Cách chạy: `docs/bat-dau.md`. Bằng chứng: `benchmark/smartcity-f1/jetracer-5-20261213/`. Bag nằm ở `D:\JetRacer-bags` (ngoài repo) và trên xe.

### F2 — Bản đồ sa bàn và định vị (đã triển khai code, chờ thử tại sân)

- **Đã dùng trên xe-5:** xem bản đồ và pose SLAM trực tiếp, lưu tuyến theo điểm, chạy LiDAR tự né và cấu hình ga qua notebook. Các log theo tuyến xác nhận xe đã tiến đến waypoint và chuyển đoạn. Một số lượt dừng ở `route_blocked` hoặc `route_behind_car`. Bảng F2 đã có chức năng ghi mốc và tính sai số X/Y, chờ lượt đo mốc trên sa bàn.
- **Đã kiểm tra từ dữ liệu đã ghi:** dựng bản đồ LiDAR từ 537 scan của bag ngày 16/12, độ phân giải 5 cm, 669 pose cho phát lại. Chênh lệch cực đại giữa quỹ đạo SLAM và odometry sau căn gốc khoảng 0,80 m. Số này đo độ khác nhau giữa hai phép ước lượng. Sai số ngoài sa bàn cần số đo mốc thật.
- **Bản mới trên PC:** notebook mặc định theo hướng và quãng tiến từng đoạn, dùng LiDAR chọn lối vòng. Tuyến có thể bắt đầu từ vị trí hiện tại và không dùng lệch tâm nét vẽ làm điều kiện dừng. Đã kiểm thử với tọa độ của lượt mắc ở góc cua. Cần đồng bộ lên xe-5 khi online, rồi làm các bài thử trong [checklist F2](smartcity-f2.md#checklist-thử-trên-sa-bàn). Mức 0,80 m/s đã có bằng chứng về lệnh trong phát lại và mô phỏng. Tốc độ thực, quãng dừng và khả năng né trên sa bàn cần đo thêm.
- **Đã triển khai trên PC:** `tools/f2_lane_map.py` sửa méo, hiệu chuẩn ảnh xuống mặt sàn bằng các mốc đo, dùng TF cùng thời điểm ảnh và cộng quan sát thành lớp vạch. Lớp này chỉ nạp trên đúng bản đồ đã dùng khi ghép. Đã thử trọn luồng với rosbag giả lập và kiểm tra từ chối sai bản đồ. Còn cần ảnh caro, mốc đo và bag camera thực nghiệm trên xe.
- **Đã triển khai trên PC:** bảng F2 lưu lưới và tuyến với mã bản đồ chung. Sau khi khởi động lại, chọn mốc và hướng gần đúng, khớp scan LiDAR quanh mốc rồi dùng TF trong phiên mới đã quy đổi sang hệ bản đồ lưu. Bộ điều khiển kiểm tra đăng ký khớp đúng bản đồ và phiên ROS. Mô phỏng kiểm tra pose khớp, hành lang mơ hồ và việc từ chối phiên cũ. Trong kiểm tra 10 scan của bag đã dùng dựng bản đồ, chênh lệch cực đại so với TF ghi trong bag là 10,6 cm và 3,88°. Đây là đối chiếu cùng nguồn, chưa đo độ chính xác ngoài sa bàn.
- **Đã kiểm thử tích hợp trên PC:** dashboard với ROS giả lập lưu và đọc lại cùng tuyến, khớp pose trong phiên mới, nạp lớp vạch đúng mã bản đồ và bỏ pose căn cũ khi đổi phiên lần nữa. Bộ Smartcity và DecisionLog trong workspace đạt 181 test.
- **Giữ tâm đường bằng LiDAR (17/12, chỉ kiểm thử giả lập):** `runtime/lidar_centering.py`, bật bằng `decision_node.py --gap --center`; xem [bat-dau.md](bat-dau.md). Thử bằng scan ray-cast từ `tools/f2_recorded_map.json`: ở các pose thấy cả hai tường, sai số offset trung vị 0,013 m (p90 0,29 m), lái đúng hướng về tim ở 15/16 pose lệch hơn 8 cm; mô phỏng vòng kín với mô hình quay giả định, lệch tim trung vị 0,12 m (chỉ `gap`) xuống 0,08 m (có `--center`), p90 và lớn nhất không đổi vì ở cua vẫn do `gap_follow` quyết định. **Đính chính:** bản đồ này (bag 16/12) phần lớn là sàn trống, chỉ một khối được LiDAR vẽ rõ, nên con số "đường rộng khoảng 0,76 m" và "12% quỹ đạo cách tường dưới 15 cm" nêu trước đó **không đại diện cho sa bàn có đủ khối**; bề rộng đường thật chưa đo.
- **Đồ thị đường tim và lập tuyến (17/12, chỉ kiểm thử giả lập):** `runtime/road_graph.py` (bản đồ → khoảng cách tới tường → xương → đồ thị; chọn nhánh theo `left/straight/right` ở ngã tư; báo các cua kèm góc) và `runtime/smartcity_planner.py` (`PlannedRouteFollower`: bám đường tim bằng `RouteFollower`, giảm tốc trước cua, lùi về bộ lái nền khi không có pose, ra khỏi đồ thị, bản đồ hết hoặc đường bị chặn). Bật bằng `decision_node.py --gap --center --auto-route --turns left,right`. Trên sa bàn vẽ tay (đường 0,8 m, 3×2 khối) với xe động học mô phỏng: đi đúng thứ tự rẽ, qua hộp chắn nửa đường mà đồ thị không biết, không chạm tường. Mô hình quay xe và gia tốc phanh (`decel_mps2` 0,25) là **giả định**. Trên bản đồ thật ngày 16/12 đồ thị không có nghĩa (phần lớn là sàn trống không có tường để định đường). Chưa chạy trên xe, chưa biết thời gian dựng đồ thị trên Jetson (PC: 0,4 s với 68 nghìn ô).
- **Lùi có giới hạn khi kẹt (17/12, chỉ kiểm thử giả lập):** `runtime/recovery.py`, `decision_node.py --gap --recover --car-rear-m <số đo>`; xem [bat-dau.md](bat-dau.md). Xe đứng yên 1,5 s với lý do có thể gỡ thì lùi thẳng tối đa 0,35 m ở 0,10 m/s khi LiDAR thấy đủ chỗ sau đuôi xe, tối đa 3 lần. Trong mô phỏng (xe quay mặt vào tường cách 0,45 m, tuyến cần rẽ bắc) không có lùi thì xe đứng im 60 s, có lùi thì lùi một lần rồi đi tiếp. Notebook F2 có ô **Lùi khi kẹt** (mặc định tắt), dùng `car_rear_m` 0,157 m (đo 17/12 bằng LiDAR, một lần). **Chưa xác minh trên xe:** `linear.x` âm có lùi không, quãng trôi khi lùi, LiDAR có thấy thân xe phía sau không, `car_rear_m` (chưa đo).
- **Trạng thái F2 theo checklist rút gọn (17/12, người chạy báo và log trên xe):** bài né vật và bài lùi gỡ kẹt xong. Lùi chạy thật trên xe-5 (mỗi lượt 2 đến 3 lần, không hết số lần cho phép). Còn lỗi cảm biến, quãng dừng ở từng nấc tốc độ, tốc độ thật và một lượt dài có log. Hai thay đổi sau các lượt này (lùi nhanh hơn, giữ phía rẽ và giới hạn tốc độ đổi lệnh lái) mới kiểm thử giả lập, chưa thử trên xe.
- **Chờ xe:** đồng bộ bản cuối lên Jetson, đo sai số thật tại các mốc, thử đổi phiên ROS và dùng lại tuyến, khảo sát vạch làn, thử dừng/né và đo tốc độ cùng quãng dừng. Việc dùng bản đồ lưu sẵn khi thi vẫn chờ xác nhận từ BTC. [Cách dùng và checklist F2](smartcity-f2.md)

### F3 — Dashboard 2D và thiết kế kịch bản (đã triển khai trên PC)

- `tools/build_f3_dashboard.py` tạo trang chạy trên PC từ bản đồ F2 và quỹ đạo thật. Có thanh phát lại, đặt/kéo và chỉnh kích thước vật cản, đặt/xoay biển, tạo đoạn một/hai chiều, đảo hướng và lưu/nạp JSON cùng bản đồ. Khi có CSV khớp lượt, dùng timestamp trong bag và yaw của SLAM.
- Kịch bản giữ nguyên frame `map`, đơn vị mét và mã định danh bản đồ. Đối tượng do người dùng đặt hiển thị riêng với các vật đã quan sát bằng LiDAR. F3 dùng để chuẩn bị và đối chiếu bài thử.
- **Đã kiểm tra trên PC:** dựng trang có 669 pose với thời gian trong bag, tua từ 0,22 tới 66,96 giây, đặt/kéo đối tượng, đảo chiều lưu thông, xuất và nạp lại bố trí ba đối tượng. Đã thử URL F3 và các cảnh báo mất lưới, TF, kết nối và tự phục hồi bằng ROS giả lập. Bộ Smartcity và DecisionLog đạt 183 test.
- **Trực tiếp từ F2:** bảng `/f3` đọc lưới LiDAR và TF `map → base_footprint` qua cùng tunnel SSH của F2. Tách trạng thái lưới cũ, mất TF và mất kết nối. Giữ lưới cuối khi gián đoạn và ẩn dấu xe nếu mất TF hoặc kết nối. Mã phiên ROS và tiến trình SLAM ngăn dùng vị trí mới với bản đồ phiên trước.
- **Chờ xe:** đối chiếu hướng và vị trí giữa F2/F3 trên sa bàn, thử mất kết nối và khởi động lại ROS. [Cách dùng và checklist F3](smartcity-f3.md)

**Bài 3 trên mô phỏng 3D (25/12, chỉ kiểm thử giả lập):** `camera_only/sim/decide.py` có LiDAR, vách và vật cản, camera khớp số đo xe 5; `runtime/jet5_decide.py` ghép LiDAR lái với camera đọc đèn. Kết quả, lý do mô phỏng cũ lệch thực tế và số còn giả định: [bai3-mo-phong.md](bai3-mo-phong.md). Chương trình cho xe là `tools/decide_drive.py` (không ROS), **chưa chạy trên xe**: [bai3-chay-xe.md](bai3-chay-xe.md). Người dùng xác nhận sa bàn Bài 3 có vách.

### F4 — Mô phỏng hình học xe (chưa bắt đầu)

Mô hình xe đạp động học, đổi chiều dài/rộng/chiều dài cơ sở/góc lái tối đa, kiểm tra va chạm và ôm cua. Mô phỏng camera/LiDAR, học liên tục và reinforcement learning là phạm vi "phiên bản sau", khó kịp tiến độ.

## 6. Phát hiện và rủi ro đang mở

- **Odometry đáng ngờ** (suy luận từ `slam-20261210T093007Z.log`, chưa tìm nguyên nhân): trong 1.041 lần cập nhật gmapping, x và y luôn bằng 0, yaw chỉ tăng (≈ 4°/s lúc đầu, ≈ 7°/s trong lúc ghi `stationary`). Chưa dùng `/odom` làm nguồn vị trí.
- LiDAR 2D: thể lệ nói thẳng vật thấp dưới mặt phẳng quét chỉ camera thấy được, và khu thiếu sáng buộc dựa vào LiDAR. Pipeline phải dùng cả hai.
- Log SLAM kết thúc khoảng 09:39:03Z, trước lượt `driven` lúc 09:40:48Z, nên không phản ánh lượt đó.
- Tên và nhãn file khớp với nội dung (đã kiểm), nhưng nhãn "driven" chưa có bằng chứng xe thật sự chạy.

### Đo thêm ngày 13/12/2026 (qua SSH `jetson@jetracer-5` và bag đã tải về)

Mục này mới hơn các dòng ở trên; nếu mâu thuẫn thì theo mục này.

- **Đã xác minh trên xe:** Python 3.6.9 (`python3`) và 2.7.17 (`python`). `python` import được `rosbag`; `python3` import `rosbag` lỗi thiếu `Cryptodome`; `python3` import `rospy` bị `Illegal instruction` (chưa rõ nguyên nhân). `check_bag.py` chạy bằng `python`, `record_run.py` bằng `python3`. Ổ đĩa còn trống 87 GB. Đồng hồ xe dùng múi giờ PST.
- Hai bag buổi 1 đã sao lưu về `D:\JetRacer-bags` (ngoài repo), mã băm SHA-256 khớp `raw-bags.sha256`. `replay_bag.py` **đã chạy trên cả hai bag thật** (encoding ảnh của gscam được hỗ trợ); trang ở `reports/smartcity-replay/` (git bỏ qua).
- **Lượt `driven` thật ra xe không chạy:** LiDAR thay đổi trung vị 1 mm so với khung đầu, khung hình camera không đổi (chỉ có một bàn tay lọt vào khoảng giây 24). Không biết bánh có quay không. Đừng dùng lượt này làm bằng chứng xe đang chạy.
- **Camera trong cả lượt chỉ thấy một mặt tối ở rất gần, viền trắng phía dưới,** không thấy đường. Chưa rõ do bị che, còn nắp/phim hay do chỗ đặt xe. Phải kiểm tra trước lượt ghi tiếp theo.
- **`/odom` trôi yaw, đã xác nhận bằng bag:** xe đứng yên nhưng yaw đổi 76,6° trong 19,9 s (`stationary`) và 114,2° trong 29,9 s (`driven`), khoảng 3,8°/s; x, y luôn bằng 0. Con số này thay cho ước lượng từ log gmapping ở mục 6. Chưa dùng `/odom`.

### Buổi 2 trên xe qua SSH (13/12/2026, đã xác minh trên xe)

- **ROS qua SSH:** `.bashrc` trên xe đặt `ROS_MASTER_URI` và `ROS_HOSTNAME` theo tên cũ `nano-4gb-jp451`, tên này không phân giải được. Ở **mọi** cửa sổ SSH chạy trước: `export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost` (chỉ có hiệu lực trong cửa sổ đó; máy khác sẽ không nối được vào ROS).
- **Camera:** gặp `Failed to create CaptureSession`; đã hết sau `sudo systemctl restart nvargus-daemon` rồi chạy lại `csi_camera.launch`. Sau đó 20,0 Hz. `camera_info` có `K`, `D` khác 0 (nạp từ `cam_640x480.yaml`, chưa kiểm chứng độ đúng).
- `record_run.py --preset` đã chạy trên xe: từ chối đúng khi camera không phát, và ghi thành công lượt 5 giây. Bag `camcheck` phát lại trên laptop: camera 20,0 Hz, LiDAR 7,97 Hz, odom 23,4 Hz, camera thấy rõ cảnh trước xe (ảnh hơi ám hồng ở giữa).
- **Yaw:** đứng yên 10 giây không đổi (không tái hiện được mức trôi 3,8°/s của buổi 1, chưa rõ vì sao). Xoay xe bằng tay khoảng 90°, `/odom` và `/imu` cùng đổi khoảng -91° (chiều xoay thực tế chưa xác nhận).

### Lái thử, bag `drive2` (13/12, bánh kê hổng, đã xác minh trên xe)

- **Đường lệnh lái:** `/cmd_vel` → node `/jetracer` (C++, gửi 50 lần/giây) → vi điều khiển qua serial `/dev/ttyACM0`. Đường ROS không dùng PCA9685 trực tiếp như ghi chú cũ. Node đặt lệnh về 0 nếu quá **1 giây** không có `/cmd_vel` mới (đọc mã nguồn và đo được đúng 1,0 s).
- **Đối chiếu:** `/motor/lset|rset` đổi sau lệnh 20–40 ms. `linear.x = 0.15` cho set 16/16; thêm `angular.z = +0.2` cho 14/18 (trái), `-0.2` cho 18/14 (phải). Người dùng nhìn thấy bánh trước bẻ trái rồi phải, đúng thứ tự.
- `/motor/lvel|rvel` dao động quanh giá trị đặt: nhiều khả năng là phản hồi đo được (encoder), chưa kiểm chứng.
- **Odom:** `/odom_raw` và `/odom` đổi theo bánh dù xe đứng yên (kê hổng), tức odom lấy từ bánh. x, y bằng 0 ở buổi 1 là vì xe chưa từng chạy. Yaw của `/odom` theo IMU và không đổi (đúng); yaw của `/odom_raw` đổi theo lệnh lái. `twist` của `/odom` luôn bằng 0, dùng `/odom_raw` nếu cần vận tốc. `/odom_raw` báo 0,10 m/s khi đặt 0,15; chưa đo trên sàn để biết số nào đúng.
- `rostopic pub` chạy ở cửa sổ khác dễ lệch khỏi khoảng ghi; hãy đợi `rosbag` subscribe `/cmd_vel` rồi mới phát.

### Bài 2: logic né vật cản (bắt đầu 13/12, chạy trên xe 14/12)

**Trên xe 14/12 (người dùng quan sát và log dán lại):** `decision_node.py --drive` chạy được; với hộp hẹp xe rẽ né (`avoid_left`). Vật phẳng rộng 37 cm làm cả ba hành lang bị chặn khi `lane_shift_m` = 0,3, nên xe dừng. Đã tăng lên 0,4 và kiểm thêm dải giữa hai hành lang (chỉ kiểm thử giả lập). Chưa đo bề rộng đường sa bàn, nên chưa biết lệch 40 cm có ra khỏi đường không. Các gạch đầu dòng dưới đây ghi từ 13/12.

- `runtime/obstacle_avoidance.py` (chỉ thư viện chuẩn, không ROS, không phát lệnh): trạng thái `forward` / `slow` / `avoid_left` / `avoid_right` / `stop`; ba hành lang trái, giữa, phải; lọc cụm nhiễu; giữ bên đã chọn; dừng khi scan cũ hoặc ít điểm hợp lệ. Có `allowed_sides` để phần bám làn cấm một bên.
- `configs/smartcity_avoidance.json`: **`car_half_width_m` và `car_front_m` chưa đo**, ngưỡng và tốc độ là giá trị ban đầu.
- `tools/run_avoidance_on_bag.py`: chạy logic trên bag, ghi log quyết định (dùng `runtime/decision_log.py`) theo mốc thời gian của bag. Đây là chạy offline, xe không lái theo các quyết định này.
- **Hướng LiDAR:** `/tf` của xe khai `laser_frame` quay 180° so với `base_footprint` (góc 0° hướng ra sau). Hai quan sát trong bag khớp với điều này (bàn tay bên phải, vật chắn trước mũi); chưa thử bằng vật đặt có chủ đích. `replay_bag.py` vẫn vẽ theo khung LiDAR, tức ngược với thân xe.
- Trên các bag hiện có, logic ra `stop` 100% vì xe để trên bàn có vật sát mũi. **Chưa có dữ liệu nào ở chỗ trống để đánh giá việc né.**
- Giới hạn: không thấy vạch làn và vật thấp hơn mặt quét, không tự về làn sau khi né, "không có phản hồi" được coi là trống.
- Node ROS mới có ở dạng chạy bóng (`tools/decision_node.py`), viết cho Python 2.7 vì `python3` import `rospy` đang crash. Chưa chạy trên Python 2.7 thật.

## 7. Câu hỏi mở

1. Technical Guideline của Chung kết: định dạng log, ngưỡng, danh mục tham số được chỉnh, kịch bản, checkpoint.
2. Bản đồ lưu sẵn trên xe có được dùng khi thi không (8.6d)?
3. Ghi ảnh nén thay cho ảnh thô có được chấp nhận không?
4. BTC có cấp launch/package riêng cho ngày thi, hay vẫn dùng `jetracer_ros` hiện tại?
5. Khi chạy thật trên sàn sẽ lái bằng gì? (Mới thử bằng `rostopic pub`; xe không có `teleop_twist_keyboard`.)
6. Xe thi ngày 26/12 là xe nào, cấu hình có đúng như `jetracer-5`?
7. Còn bao nhiêu ca Shared Lab đến 24/12?
8. Kích thước thật của sa bàn và vị trí các yếu tố riêng của Bài 3.

## 8. File bằng chứng và công cụ trong repo

| Đường dẫn | Nội dung |
|---|---|
| `benchmark/smartcity-f1/jetracer-5-20261210T093028Z/` | Log từ xe ngày 10/12: `topics.json`, `rostopic-list.log`, `sensor-check.log`, `camera-*.log`, `slam-*.log`, `*.meta.json`, `*.end.json`, `*.check.json`, `raw-bags.sha256`. File `.bag` không có trong repo |
| `tools/probe_smartcity_topics.py` | Kiểm kê tên và kiểu topic. Chỉ đọc |
| `tools/record_run.py` | Ghi một lượt (ROS 1). Từ chối nếu topic chưa có publisher, sẽ ghi đè, hay thiếu dung lượng. Không phát lệnh lái |
| `tools/replay_bag.py` | Phát lại bag trên laptop thành một trang HTML (cần `requirements-smartcity-laptop.txt`, cài trong `.venv`). Chỉ đọc bag |
| `tools/check_bag.py` | Báo cáo đo từ bag. Python 2.7 hoặc 3 (chưa thử trên 2.7 thật). Không có ngưỡng mặc định |
| `runtime/decision_log.py` | Ghi JSON-lines cho quyết định lái; Python 2.7 và 3 |
| `tools/decision_node.py` | Node ROS quyết định (Python 2.7). Mặc định chạy bóng; `--drive` (tối đa 300 s) mới phát `/cmd_vel`; đã chạy trên xe 14/12 |
| `runtime/gap_follow.py`, `configs/smartcity_gap.json` | Đi theo khoảng trống (`decision_node.py --gap`). Thêm 14/12, chỉ kiểm thử giả lập |
| `tools/bag_speed.py`, `configs/smartcity_record_jetracer5_speed.json` | Tốc độ từ bag (`/odom_raw` so với `/cmd_vel`), bộ ghi không camera. Chưa hiệu chỉnh bằng thước. Thêm 15/12, kiểm thử giả lập |
| `tools/summarize_run.py`, `docs/smartcity-nhat-ky-chay.md` | Tóm tắt mỗi lượt chạy (thời gian, dừng, đổi trạng thái, tốc độ theo lệnh) và nhật ký chạy thử theo ngày. Thêm 15/12, kiểm thử giả lập |
| `tools/show_decisions.py` | In log quyết định dễ đọc, kèm vị trí và kích thước vật đang chặn |
| `tools/check_decisions.py` | Trên laptop: đối chiếu quyết định trong bag với scan và file log |
| `configs/smartcity_record_jetracer5_decision.json` | Preset ghi kèm `/smartcity/decision`, `/odom_raw`, motor |
| `docs/bat-dau.md` | Việc tiếp theo và lệnh chạy từ lúc mở máy |
| `configs/smartcity_record_jetracer5.json` | Preset topic đã kiểm chứng và tốc độ ghi đo được (18,6 MB/s) |
| `tests/test_smartcity_*.py`, `tests/test_decision_log.py` | kiểm thử giả lập (106 passed ngày 14/12; phần cần `rosbags` tự bỏ qua nếu thiếu), không cần ROS, **không phải kết quả trên xe** |

Lệnh chạy kiểm thử và xem bag: xem `docs/bat-dau.md`.

## 9. Quy tắc làm việc đã thống nhất

- Trả lời bằng tiếng Việt, ngắn và cụ thể; ghi rõ phần nào đã xác minh, phần nào chưa.
- Không bịa dữ liệu, số đo, topic, tần suất hay frame ID. Không coi kết quả kiểm thử giả lập là kết quả trên xe. Thiếu xe hoặc dữ liệu thì làm phần tĩnh và kiểm thử giả lập, rồi đánh dấu "chưa xác minh".
- Không đổi pipeline Speed Track, notebook đang chạy, driver, package trên Jetson hay cài đặt của BTC. Không phát lệnh motor/servo từ công cụ ghi dữ liệu. Không tự thêm encoder hoặc IMU vào giả định.
- Không giả định ROS 1 hay 2 ngoài những gì đã đo (hiện đã đo: ROS 1 Melodic trên `jetracer-5`). Không đoán thông số từ tên sản phẩm.
- Chốt từng bước trước khi dùng trên xe. Ngày 16/12, người dùng yêu cầu xây F3 offline trong thời gian chờ xe để kiểm chứng F2.
- Lệnh ROS chạy trên Jetson, không chạy trên laptop. Không commit nếu người dùng chưa yêu cầu.
- Công cụ chạy trên xe phải tương thích Python 3.6 (`record_run.py`, `probe_smartcity_topics.py`) và `check_bag.py` còn phải tương thích Python 2.7. Công cụ chạy trên laptop (`replay_bag.py`) dùng Python 3.12 của `.venv`.
