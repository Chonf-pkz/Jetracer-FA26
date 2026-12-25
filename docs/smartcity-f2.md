# Smartcity F2 trên xe-5

## Bản đồ trực tiếp và tuyến

Mở `~/Dekisugi/smartcity-f2/smartcity_f2.ipynb` trong kernel Python 3 trên Jetson. Dừng node lái từ notebook cũ trước. Bấm **Khởi động ROS** rồi **Mở bảng F2**. Nếu SLAM đang chạy, notebook dùng phiên đó.

Khi xe có kết nối, đồng bộ bản F2 từ PowerShell ở thư mục gốc repo. Giữ file hiệu chỉnh `smartcity_gap.json` đang dùng trên xe.

```powershell
ssh jetson@jetracer-5 "mkdir -p ~/Dekisugi/smartcity-f2/runtime ~/Dekisugi/smartcity-f2/logs"
scp smartcity_f2.ipynb tools/lidar_session.py tools/decision_node.py tools/f2_dashboard.py tools/f2_map.html tools/f2_recorded_map.json tools/record_run.py configs/smartcity_record_f2.json configs/smartcity_record_sense.json jetson@jetracer-5:~/Dekisugi/smartcity-f2/
scp runtime/__init__.py runtime/decision_log.py runtime/obstacle_avoidance.py runtime/gap_follow.py runtime/lidar_centering.py runtime/road_graph.py runtime/smartcity_planner.py runtime/smartcity_lap.py runtime/smartcity_race.py runtime/smartcity_route.py runtime/smartcity_speed.py runtime/smartcity_saved_map.py runtime/recovery.py jetson@jetracer-5:~/Dekisugi/smartcity-f2/runtime/
```

Nếu dashboard cũ đang chạy, dừng phiên do notebook cũ mở rồi khởi động lại bằng bản F2 mới để nạp giao diện và mã ROS đã cập nhật.
Nếu bảng báo thiếu `tools/f2_dashboard.py` dù file `f2_dashboard.py` đã chép vào `smartcity-f2/`, chép lại `smartcity_f2.ipynb` và `lidar_session.py` từ bản này, rồi **Restart Kernel** và chạy lại cell notebook. Bản cũ ưu tiên nhầm thư mục `tools/` còn sót trên xe.

Từ PowerShell trên PC, mở chuyển tiếp cổng và giữ cửa sổ đó trong lúc dùng bảng.

```powershell
ssh -N -L 8765:127.0.0.1:8765 jetson@jetracer-5
```

Mở [bảng F2](http://127.0.0.1:8765). Chế độ **Trực tiếp từ xe** hiển thị `/map` và TF `map → base_footprint`. **Lượt đã ghi** hiển thị bản đồ dựng từ bag ngày 16/12 cùng quỹ đạo của lượt đó.

Trong chế độ trực tiếp, bấm **Lấy vị trí xe**, bấm thêm các điểm theo thứ tự và chọn **Lưu tuyến**. Bảng kiểm tra mỗi đoạn có nằm trong các ô trống của bản đồ hiện tại. Trong notebook, bật **Theo hướng tuyến F2** và chạy quan sát trước. Tuyến gắn với phiên ROS và node SLAM lúc lưu, nên cần lưu lại sau khi khởi động SLAM mới.

Xe bắt đầu đoạn đầu từ vị trí hiện tại, lấy hướng và độ dài từ từng cặp waypoint đã lưu. Nó dùng quãng tiến theo hướng đoạn để chuyển đoạn và có thể chạy lệch sang bên khi né. Xe giảm về **Khi né/chậm** lúc vào cua, chọn lối vòng hoặc chỉnh hướng gắt. Xe dừng khi hoàn thành các đoạn, mất LiDAR hoặc pose, TF nhảy lớn, vật quá gần hoặc không thấy hướng tiến phù hợp. Mỗi lượt tự lái cần người đứng cạnh.

Để thử vật cản di động, lưu tuyến khi phần đường còn trống rồi đặt vật vào sau. Trình vẽ yêu cầu tuyến gốc nằm trong ô đã quan sát và còn trống. Trong lượt chạy, theo dõi `route_direction_turn`, `route_direction_avoid` và `route_blocked`. Việc kiểm tra khoảng trống dựa trên LiDAR, nên cần đối chiếu vạch sơn trực tiếp khi thử trên sa bàn.

Để lặp lại cùng bài thử, đặt xe gần đầu đoạn đầu tiên và hướng theo tuyến. Nếu đặt xe giữa sa bàn, lượt vẫn bắt đầu từ **đoạn 1 → 2** tính từ vị trí đặt xe. Mỗi đoạn được lấy theo đúng thứ tự đã lưu, kể cả khi nhiều waypoint chồng nhau trên bản đồ.

## Dùng lại tuyến sau khi khởi động ROS

Khi chưa biết trước bố trí sa bàn, chọn **Tự lập đường LiDAR (ưu tiên thẳng)** trong notebook và bỏ chọn hai chế độ tuyến đã vẽ. Node dựng đồ thị đường tim từ `/map` đang cập nhật, ưu tiên nhánh thẳng tại ngã tư, giảm tốc trước cua và dùng LiDAR trực tiếp để né vật. Khi bản đồ còn thiếu, nó tạm dùng bộ chọn khe LiDAR; log ghi `route_mode=base_no_graph`, `base_map_ends` hoặc `planned`. Khi xe đã rời điểm xuất phát ít nhất 0,70 m, đi tích lũy ít nhất 5 m rồi quay lại trong bán kính 0,30 m với hướng lệch không quá 45° trong ba scan liên tiếp, node ghi `lap_complete` và dừng. Đây là điều kiện kết thúc theo pose SLAM, cần đối chiếu với vạch thật ngày thử. Chạy **Chạy quan sát** trước lượt lái thật.

Để ghi lượt thử Bài 2, chạy `python3 record_run.py --preset smartcity_record_sense.json --label sense --duration 240` trên Jetson trước khi bấm **Tự lái**. Preset này ghi `/scan`, `/map`, `/tf`, `/odom`, `/cmd_vel` và `/smartcity/decision`, không ghi camera. Nếu quy định yêu cầu camera phải tắt hẳn, kiểm tra và dừng node camera riêng trên xe trước lượt chạy; preset chỉ quyết định dữ liệu nào được ghi.

## Chế độ thi theo sơ đồ chiều đường

Lưu `logs/race_course.json` trong thư mục F2 trên Jetson trước lượt thử đầu tiên. Lấy `run_id` và `map_source` từ một tuyến F2 vừa lưu trên bản đồ trực tiếp. Dùng tọa độ mét của vạch xuất phát, tim đường và các ngã rẽ trên cùng bản đồ. Giữ phiên SLAM và sơ đồ này trong cả sáu lượt để vị trí và dữ liệu học dùng chung hệ tọa độ.

Ví dụ tối giản của một vòng bốn góc. Thay tọa độ, ID phiên và sơ đồ bằng số đo của sa bàn.

```json
{
  "schema_version": 1,
  "frame": "map",
  "run_id": "run_id từ F2",
  "map_source": "map_source từ F2",
  "start": "S",
  "nodes": {"S": [0, 0], "A": [2, 0], "B": [2, 2], "C": [0, 2]},
  "edges": [
    {"id": "sa", "from": "S", "to": "A", "forward": "along", "reverse": "against"},
    {"id": "ab", "from": "A", "to": "B", "forward": "along", "reverse": "against"},
    {"id": "bc", "from": "B", "to": "C", "forward": "along", "reverse": "against"},
    {"id": "cs", "from": "C", "to": "S", "forward": "along", "reverse": "against"}
  ]
}
```

Mỗi đoạn có hướng riêng cho lượt xuôi và lượt ngược. `along` cho phép đi từ `from` tới `to`, `against` cho phép chiều ngược lại, `both` cho phép cả hai, `closed` đóng đoạn. Có thể thêm `"via": [[x1, y1], [x2, y2]]` cho đoạn cong. Đặt vạch xuất phát làm một nút và chia tim đường tại các ngã rẽ. Xe được kiểm tra vị trí và hướng ở vạch trước khi chạy.

1. Bật **Chế độ thi theo sơ đồ chiều đường**. Chọn **Chạy thử**, lượt 1, 2, rồi 3. Chế độ **Tự chọn** mặc định lần lượt xuôi, ngược, xuôi trong giai đoạn này. Bấm **Xem chiều chạy**, đặt và hướng lại xe ở vạch trước mỗi lượt.
2. Chọn **Chính thức**. Lượt 1 chạy xuôi và lượt 2 chạy ngược. Với lượt 3, **Tự chọn** lấy thời gian hoàn thành tốt nhất trong hai lượt chính thức đầu. Nếu cả hai chưa hoàn thành, bộ chọn dùng các lượt thử đã hoàn thành. Có thể chọn chiều lượt 3 thủ công. Xem chiều chạy trước khi đặt xe.
3. Node tự đọc log `decision_*.jsonl` từ các lượt thử có phát lệnh lái. Một lần xác nhận bị chặn làm xe giảm về mức **Khi né/chậm** trên đoạn đó. Hai lượt thử độc lập cùng xác nhận bị chặn theo một hướng sẽ loại đoạn khỏi tuyến của hướng đó nếu chưa có lượt thử đi qua thành công. Giữ cả file `.meta.json` của mỗi log. Chạy quan sát có thể dùng để kiểm tra trước và được loại khỏi dữ liệu học.

Khi chạy, node tìm vòng hợp lệ ngắn nhất theo chiều đã chọn. Nếu LiDAR xác nhận bị chặn, xe ghi lại đoạn, lùi theo vệt đã chạy về trước ngã rẽ còn lối đi hợp lệ, dừng đổi số rồi chạy tiếp. Khi lùi, thiếu dữ liệu hoặc thiếu khoảng trống phía sau làm xe dừng. Log ghi `race_blocked_arc`, `race_backtrack`, `race_junction_reached` và `lap_complete`.

1. Khi bản đồ đã rõ và tuyến còn trống, bấm **Lưu tuyến**, rồi **Lưu bản đồ và tuyến**. File `~/Dekisugi/smartcity-f2/logs/f2_saved_map.json` chứa lưới LiDAR và các waypoint cùng hệ tọa độ. Sao lưu file này về PC.
2. Trong phiên ROS mới, đặt xe đứng yên ở một mốc đã biết, thuận tiện nhất là đầu tuyến. Mở **Bản đồ đã lưu**, bấm **Chọn mốc và hướng xe**, bấm vào vị trí gần đúng của xe rồi bấm một điểm theo hướng đầu xe.
3. Bảng tìm pose trong vùng quanh mốc bằng cách khớp scan LiDAR với bản đồ lưu. Nếu dữ liệu thưa, nhiều pose khớp tương tự hoặc kết quả ở mép vùng tìm kiếm, bảng yêu cầu chọn lại mốc. Kết quả thành công hiện mũi tên xe trên bản đồ lưu và ghi `logs/f2_registration.json`.
4. Bật **Theo tuyến trên bản đồ lưu** trong notebook và **Chạy quan sát**. Khi kết quả phù hợp, chuyển sang **Tự lái**. File định vị chỉ hợp lệ với đúng bản đồ, phiên ROS và node SLAM đã khớp. Sau lần đổi phiên tiếp theo, lặp lại thao tác chọn mốc.

Phép khớp tìm gần vị trí và hướng do người dùng cung cấp. Để thử khả năng giữ đúng hệ tọa độ, ghi các mốc sau khi định vị lại và so với lượt cũ. Pose sau đó dùng TF SLAM của phiên hiện tại quy đổi sang bản đồ lưu. Bộ điều khiển vẫn nhận scan LiDAR trực tiếp để né vật.

## Ghép vạch camera lên bản đồ trên PC

**Thu dữ liệu trên xe**

1. Cố định gá camera và dùng ảnh đúng độ phân giải ROS. Lấy `intrinsics.json` từ hiệu chuẩn camera bằng bảng caro.
2. Đặt các mốc phẳng trước xe. Với mỗi mốc, ghi tọa độ ảnh gốc `pixel: [u, v]` và tọa độ sàn `base_xy_m: [x, y]`, tính theo mét từ gốc xe. X hướng về trước, Y hướng sang trái. Phân bố mốc trái, phải, gần và xa. File đo có hai danh sách `fit` và `check`. Dùng ít nhất 4 mốc để khớp và 2 mốc độc lập để kiểm.
3. Bắt đầu ghi bằng `smartcity_record_f2.json`. Khi recorder đang ghi, bấm **Lưu bản đồ và tuyến** để bag chứa chính lưới `/map` đã lưu. Thu đoạn thẳng, đoạn cong và giao lộ. Chép bag cùng `f2_saved_map.json` về PC.

**Xử lý trên PC**

```powershell
python -m pip install -r requirements-smartcity-laptop.txt
python tools/f2_lane_map.py fit --intrinsics intrinsics.json --measurements floor_points.json --output ground_projection.json
python tools/f2_lane_map.py map f2_capture.bag --saved-map f2_saved_map.json --calibration ground_projection.json --output f2_lane_layer.json
```

Lệnh `fit` sửa méo trước khi khớp phép chiếu và báo sai số từng mốc kiểm theo mét. Lệnh `map` tìm liền mạch TF `map → odom → base_footprint` tại timestamp ảnh, giữ vạch trắng trong vùng đã đo, chiếu các điểm xuống sàn rồi cộng quan sát vào lưới. Mặc định mỗi ô cần xuất hiện ở ít nhất 3 ảnh được lấy mẫu. Bag sai bản đồ hoặc ảnh sai độ phân giải bị từ chối.

Chép `f2_lane_layer.json` vào `~/Dekisugi/smartcity-f2/logs/`, chọn **Bản đồ đã lưu** để xem lớp màu tím. Lớp vạch gắn với mã bản đồ và chỉ xuất hiện trên đúng lưới. Đối chiếu lại bằng ảnh và thước ở đoạn giữ riêng, nhất là cua, giao lộ và vạch bị che. Lớp vạch hiện phục vụ bản đồ và kiểm tra. Bộ điều khiển tránh vật hiện dùng LiDAR.

[Hiệu chuẩn và phép chiếu OpenCV](https://legacy-docs.opencv.org/4.x/d9/dab/tutorial_homography.html) · [Khớp scan theo tương quan](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra)

## Ga thích ứng

**Tốc độ tối đa** là trần đặt cho lượt, **Khi né/chậm** là mức tham chiếu cho đoạn khó. Với **Ga thích ứng**, node giảm tốc theo khoảng trống phía trước, khoảng trống theo hướng định đi và độ bẻ lái. Khi khoảng trống thu hẹp, lệnh giảm xuống dưới mức né/chậm và về 0 ở ngưỡng dừng. Giá trị mặc định đọc từ cấu hình trên xe.

Có thể đặt trần **0,80 m/s** trong **Chạy quan sát** hoặc **Tự lái** với **Ga thích ứng**. Khi chưa có dữ liệu đo phanh, xe duy trì tối đa **0,30 m/s** cho tới khi có đủ bốn scan liên tiếp quan sát được phía trước và đường thẳng thoáng. Với cấu hình LiDAR 2 m hiện tại, lệnh bắt đầu tăng trên 0,30 m/s khi khoảng trống vượt 1,45 m và đạt trần đã chọn khi khoảng trống đạt 2 m. Xe tăng lệnh từng bước và về mức **Khi né/chậm** khi rẽ. Scan quá 0,30 giây trong chế độ thử tốc độ cao đưa lệnh về 0.

Để dùng giới hạn theo số đo thực tế, có thể thêm `~/Dekisugi/smartcity-f2/smartcity_braking.json`. File cần các trường sau.

- `vehicle` là hostname của xe đã đo, ví dụ `jetracer-5`.
- `margin_m` là khoảng dự phòng sau khi dừng, tính bằng mét.
- `measurements` là danh sách cặp `[tốc độ lệnh m/s, quãng dừng đo được m]` theo tốc độ tăng dần. Bắt đầu ở mức đã đo không quá 0,30 m/s và có số đo tới mức muốn chạy.

Mỗi quãng dừng cần tính từ thời điểm LiDAR phát hiện điều kiện phanh tới khi xe đứng yên, gồm độ trễ phát hiện, điều khiển và quãng trôi. Lấy quãng dài nhất trong các lần đo tại cùng mức, với cấu hình xe sẽ dùng để thi. Tầm nhìn LiDAR dùng trong bộ điều khiển phải đủ cho quãng đó cộng khoảng dự phòng. Tham khảo [hướng dẫn đo phanh và tăng từng nấc](ban-giao-16-12.md#bước-3-đo-phanh-và-khoảng-lidar-đến-mũi-xe).

Bỏ chọn **Theo hướng tuyến F2** để thử riêng chế độ LiDAR tự chọn hướng né.

Thử cùng một tuyến với hai cấu hình và so thời gian, số lần dừng, đổi hướng và khoảng trống nhỏ nhất. Dùng bộ ghi `smartcity_record_jetracer5_speed.json` để kiểm tra lệnh và phản hồi motor.

### Chọn tốc độ thi từ lượt toàn sa bàn

Ngày thử đầu tiên, giữ **Khi né/chậm** ở 0,15 m/s, bật **Ga thích ứng** và **Tự lập đường LiDAR (ưu tiên thẳng)**. Bắt đầu với trần 0,25 m/s; chỉ tăng lên 0,30 rồi 0,40 m/s sau khi có hai lượt hoàn thành cùng một bố trí, không chạm vật và không cần người can thiệp ở nấc trước. Không suy ra tốc độ thi từ các lượt phanh thẳng. Giữ nguyên vị trí xuất phát, hướng đầu xe, vật cản và mức pin gần nhau khi so hai trần tốc độ.

Chép mỗi `decision_*.jsonl` cùng file `.meta.json` tương ứng về PC. Tạo `sense_runs.json` gồm một dòng cho mỗi lượt; `completed`, `collisions`, `interventions` phải ghi theo quan sát thực tế, không suy từ log:

```json
{"runs": [
  {"course": "bo-tri-1", "log": "D:/JetRacer-bags/decision_A.jsonl", "cruise_mps": 0.25, "completed": true, "collisions": 0, "interventions": 0},
  {"course": "bo-tri-1", "log": "D:/JetRacer-bags/decision_B.jsonl", "cruise_mps": 0.25, "completed": true, "collisions": 0, "interventions": 0}
]}
```

Chạy `python tools/select_sense_speed.py sense_runs.json`. Công cụ chỉ đề xuất mức có ít nhất hai lượt hoàn thành sạch trên cùng bố trí, **log có `lap_complete` khi xe quay lại điểm xuất phát**, **khoảng trống phía trước khi xe còn tiến ít nhất 0,10 m**, không lỗi cảm biến hoặc hết lượt lùi; chọn theo **trung vị thời gian hoàn thành**, rồi in số lần lùi và khoảng trống nhỏ nhất để xem lại. Có thể đặt `minimum_moving_clearance_m` trong manifest theo khoảng dự phòng đã đo trên xe. Nếu trả `null`, chưa đủ dữ liệu để chốt tốc độ. Thử lại mức đã chọn ở một bố trí khác trước ngày thi; kết quả giả lập hoặc một lượt đơn lẻ không đủ xác nhận độ ổn định.

## Đo sai số vị trí

Đặt xe đứng yên tại mốc đầu và căn hướng xe theo trục X đã đo. Bấm **Đặt gốc đo**. Tại mỗi mốc tiếp theo, dừng xe, nhập X/Y đo bằng thước theo trục tương đối và bấm **Ghi mốc**. Giao diện hiển thị sai số Euclid theo mét. Các mốc được ghi vào `logs/f2_reference_*.json`.

Để ghi một lượt F2 có camera, LiDAR, TF và bản đồ SLAM, bắt đầu ghi khi xe còn đứng yên rồi đợi dòng `Recording to ...`.

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
unset ROS_IP
export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311
cd ~/Dekisugi/smartcity-f2
python3 record_run.py --preset smartcity_record_f2.json --label f2_map --duration 60
```

## Checklist thử trên sa bàn

**Mục đích của F2 (chốt 17/12, theo đề thi chỉ dùng LiDAR):** có bằng chứng từ xe thật rằng xe (1) thấy vật cản và né hoặc dừng được, (2) lùi gỡ kẹt được khi bị chặn, (3) chạy nhanh nhất mà vẫn dừng kịp, theo quãng dừng đã đo, và (4) mọi lượt đều có log khớp hành vi xe để làm Technical Paper và log vận hành (thể lệ 8.6e). Bản đồ và tuyến chỉ là công cụ phục vụ bốn việc này, không phải đích. Các bài sau đây đã **bỏ** vì không phục vụ bốn việc trên hoặc phụ thuộc việc chưa chắc: đo sai số vị trí bằng mốc thước, ghép vạch camera, dùng lại bản đồ và tuyến sau khi khởi động lại ROS (chờ BTC xác nhận được dùng bản đồ lưu sẵn), ghi thử toàn sa bàn để dựng bản đồ 3D.

| # | Bài thử | Cách thực hiện | Đạt khi | Ai làm |
|---|---|---|---|---|
| 1 | Né hộp và vật chắn kín | Đặt hộp có khe trái, khe phải rồi vật chắn kín ngang đường. Mỗi bố trí một lượt, 0,20 / 0,15 m/s | Xe chọn khe khi đủ chỗ, không chạm vật. Vật kín thì lệnh về 0. Ghi số lần chạm và lần phải can thiệp | **Bạn** đặt vật, chạy. Tôi đọc log |
| 2 | Lùi gỡ kẹt | Bật ô **Lùi khi kẹt**. Đặt tấm chắn ngang đường cách mũi 0,3 m, phía sau trống 1 m | Xe lùi, đi tiếp hoặc đổi hướng, tối đa 3 lần rồi dừng với `recovery_exhausted`. Thử cả khi phía sau có vật cách đuôi dưới 0,25 m: không lùi, ghi `recovery_no_room` | **Bạn** |
| 3 | Dừng khi lỗi cảm biến | Bấm **Dừng node** và rút nguồn LiDAR khi kê bánh | Log ghi nguyên nhân, lệnh về 0, node kết thúc | **Bạn** |
| 4 | Quãng dừng ở từng tốc độ | Theo [Đo quãng phanh](bat-dau.md#cách-đo-car_front_m-car_rear_m-nửa-bề-rộng-và-quãng-phanh). Mỗi nấc 0,15, 0,20, 0,25, 0,30 m/s ít nhất 5 lần | `tools/braking_table.py` tạo được `smartcity_braking.json` | **Bạn** đặt tấm chắn, chạy 5 lượt mỗi nấc, kéo log (không cần thước: quãng dừng lấy từ log). Tôi chạy công cụ |
| 5 | Tốc độ thật | Thước và đồng hồ trên đoạn thẳng 3 m ở mỗi nấc | Tốc độ thật so với tốc độ lệnh, ghi vào nhật ký | **Bạn** đo. Tôi tính |
| 6 | Lượt quan sát toàn sa bàn có log | Chạy một lượt dài ở tốc độ đã được số quãng dừng cho phép | `summarize_run.py` cho số lần dừng, lùi, khoảng trống nhỏ nhất, ngưng giữa hai quyết định | **Bạn** chạy, kéo log. Tôi tóm tắt |

**Trạng thái (cập nhật 17/12):**

| # | Trạng thái | Bằng chứng | Còn thiếu |
|---|---|---|---|
| 1 | **Xong** theo người chạy báo | Xe né được vật ở 0,15 m/s và ở mức đặt 0,5 m/s. Log `decision_20261217T1312*`, `T1314*`, `T1316*`: không có lần dừng nào kéo dài, nhưng khoảng trống phía trước nhỏ nhất 0,019 m (lượt T131209), 0,085 m (T131416), 0,193 m (T131613) | Số lần chạm vật chưa ghi. Chưa có lượt vật chắn kín với lệnh về 0 trong log. Lệnh thực tế chỉ lên tới 0,30 m/s khi thoáng và 0,12 m/s khi né vì chưa có hồ sơ phanh |
| 2 | **Xong** theo người chạy báo | Lùi chạy thật trên xe: mỗi lượt 2 đến 3 lần `recovery_backup` rồi `recovery_done`, không có `recovery_exhausted`. Đã làm nhanh hơn và giảm giật lái sau đó (xem [bat-dau.md](bat-dau.md)) | Chưa có lượt vật nằm sau đuôi xe: log chưa có `recovery_no_room`. Sau lùi xe hay quay lại cùng chỗ kẹt (3 lần liên tiếp ở T131613) |
| 3 | Chưa làm | | |
| 4 | **Xong** (đo 17 và 18/12) | 5 lượt mỗi nấc, xe không chạm tấm chắn. Quãng dừng lớn nhất từ log: **0,15 m/s 0,026 m; 0,20 m/s 0,029 m; 0,25 m/s 0,041 m; 0,30 m/s 0,040 m**. Đã tạo `configs/smartcity_braking.json` (lề 0,10 m); bản tạm 18/12 phủ 0,15 đến 0,80 m/s (0,40 đến 0,60 chỉ 2 lượt, 0,70 và 0,80 mỗi nấc 3 lượt; lề 0,15 m); quãng dừng lớn nhất 0,058 / 0,066 / 0,093 / 0,116 / 0,132 m. Số xấp xỉ tốc độ nhân chu kỳ scan 0,125 s, nên chủ yếu là độ trễ phát hiện | Chưa chép lên xe. Chỉ đo đến 0,30 m/s, trên đường thẳng, tấm chắn rộng và mềm; chưa ghi mức pin. Có file này, tốc độ trên 0,30 m/s bị **từ chối** (`braking_profile_out_of_range`) cho đến khi đo thêm các nấc cao hơn |
| 5 | **Xong** bằng LiDAR (18/12) | Tốc độ thật tính từ độ dốc khoảng trống tới tấm chắn trong 20 lượt đo phanh: lệnh 0,15 / 0,20 / 0,25 / 0,30 m/s thành 0,128 / 0,176 / 0,222 / 0,26 m/s, tức khoảng 0,86 đến 0,90 lệnh | Chưa đối chiếu thước và đồng hồ; chưa đo trên 0,30 m/s |
| 6 | Chưa làm | | |

**Xong F2 khi** bài 1 đến 4 đều đạt và có log. Bài 5 và 6 cần để viết paper. Không đạt bài nào thì không chuyển sang F3 để làm kịch bản dựa trên hành vi đó.

Mã nguồn hai tính năng đã có. Dữ liệu hiệu chuẩn camera của lần lắp hiện tại và phép đo định vị ngoài sa bàn vẫn cần thu trên xe.
