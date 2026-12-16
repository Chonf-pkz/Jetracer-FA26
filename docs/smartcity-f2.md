# Smartcity F2 trên xe-5

## Bản đồ trực tiếp và tuyến

Mở `~/smartcity-f2/smartcity_f2.ipynb` trong kernel Python 3 trên Jetson. Dừng node lái từ notebook cũ trước. Bấm **Khởi động ROS** rồi **Mở bảng F2**. Nếu SLAM đang chạy, notebook dùng phiên đó.

Khi xe có kết nối, đồng bộ bản F2 từ PowerShell ở thư mục gốc repo. Giữ file hiệu chỉnh `smartcity_gap.json` đang dùng trên xe.

```powershell
ssh jetson@100.88.31.21 "mkdir -p ~/smartcity-f2/runtime ~/smartcity-f2/logs"
scp smartcity_f2.ipynb tools/lidar_session.py tools/decision_node.py tools/f2_dashboard.py tools/f2_map.html tools/f2_recorded_map.json tools/record_run.py configs/smartcity_record_f2.json jetson@100.88.31.21:~/smartcity-f2/
scp runtime/__init__.py runtime/decision_log.py runtime/obstacle_avoidance.py runtime/gap_follow.py runtime/smartcity_route.py runtime/smartcity_speed.py runtime/smartcity_saved_map.py jetson@100.88.31.21:~/smartcity-f2/runtime/
```

Nếu dashboard cũ đang chạy, dừng phiên do notebook cũ mở rồi khởi động lại bằng bản F2 mới để nạp giao diện và mã ROS đã cập nhật.

Từ PowerShell trên PC, mở chuyển tiếp cổng và giữ cửa sổ đó trong lúc dùng bảng.

```powershell
ssh -N -L 8765:127.0.0.1:8765 jetson@100.88.31.21
```

Mở [bảng F2](http://127.0.0.1:8765). Chế độ **Trực tiếp từ xe** hiển thị `/map` và TF `map → base_footprint`. **Lượt đã ghi** hiển thị bản đồ dựng từ bag ngày 16/12 cùng quỹ đạo của lượt đó.

Trong chế độ trực tiếp, bấm **Lấy vị trí xe**, bấm thêm các điểm theo thứ tự và chọn **Lưu tuyến**. Bảng kiểm tra mỗi đoạn có nằm trong các ô trống của bản đồ hiện tại. Trong notebook, bật **Theo hướng tuyến F2** và chạy quan sát trước. Tuyến gắn với phiên ROS và node SLAM lúc lưu, nên cần lưu lại sau khi khởi động SLAM mới.

Xe bắt đầu đoạn đầu từ vị trí hiện tại, lấy hướng và độ dài từ từng cặp waypoint đã lưu. Nó dùng quãng tiến theo hướng đoạn để chuyển đoạn và có thể chạy lệch sang bên khi né. Xe giảm về **Khi né/chậm** lúc vào cua, chọn lối vòng hoặc chỉnh hướng gắt. Xe dừng khi hoàn thành các đoạn, mất LiDAR hoặc pose, TF nhảy lớn, vật quá gần hoặc không thấy hướng tiến phù hợp. Mỗi lượt tự lái cần người đứng cạnh.

Để thử vật cản di động, lưu tuyến khi phần đường còn trống rồi đặt vật vào sau. Trình vẽ yêu cầu tuyến gốc nằm trong ô đã quan sát và còn trống. Trong lượt chạy, theo dõi `route_direction_turn`, `route_direction_avoid` và `route_blocked`. Việc kiểm tra khoảng trống dựa trên LiDAR, nên cần đối chiếu vạch sơn trực tiếp khi thử trên sa bàn.

Để lặp lại cùng bài thử, đặt xe gần đầu đoạn đầu tiên và hướng theo tuyến. Nếu đặt xe giữa sa bàn, lượt vẫn bắt đầu từ **đoạn 1 → 2** tính từ vị trí đặt xe. Mỗi đoạn được lấy theo đúng thứ tự đã lưu, kể cả khi nhiều waypoint chồng nhau trên bản đồ.

## Dùng lại tuyến sau khi khởi động ROS

1. Khi bản đồ đã rõ và tuyến còn trống, bấm **Lưu tuyến**, rồi **Lưu bản đồ và tuyến**. File `~/smartcity-f2/logs/f2_saved_map.json` chứa lưới LiDAR và các waypoint cùng hệ tọa độ. Sao lưu file này về PC.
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

Chép `f2_lane_layer.json` vào `~/smartcity-f2/logs/`, chọn **Bản đồ đã lưu** để xem lớp màu tím. Lớp vạch gắn với mã bản đồ và chỉ xuất hiện trên đúng lưới. Đối chiếu lại bằng ảnh và thước ở đoạn giữ riêng, nhất là cua, giao lộ và vạch bị che. Lớp vạch hiện phục vụ bản đồ và kiểm tra. Bộ điều khiển tránh vật hiện dùng LiDAR.

[Hiệu chuẩn và phép chiếu OpenCV](https://legacy-docs.opencv.org/4.x/d9/dab/tutorial_homography.html) · [Khớp scan theo tương quan](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra)

## Ga thích ứng

**Tốc độ tối đa** là trần đặt cho lượt, **Khi né/chậm** là mức tham chiếu cho đoạn khó. Với **Ga thích ứng**, node giảm tốc theo khoảng trống phía trước, khoảng trống theo hướng định đi và độ bẻ lái. Khi khoảng trống thu hẹp, lệnh giảm xuống dưới mức né/chậm và về 0 ở ngưỡng dừng. Giá trị mặc định đọc từ cấu hình trên xe.

Có thể đặt trần **0,80 m/s** trong **Chạy quan sát** hoặc **Tự lái** với **Ga thích ứng**. Khi chưa có dữ liệu đo phanh, xe duy trì tối đa **0,30 m/s** cho tới khi có đủ bốn scan liên tiếp quan sát được phía trước và đường thẳng thoáng. Với cấu hình LiDAR 2 m hiện tại, lệnh bắt đầu tăng trên 0,30 m/s khi khoảng trống vượt 1,45 m và đạt trần đã chọn khi khoảng trống đạt 2 m. Xe tăng lệnh từng bước và về mức **Khi né/chậm** khi rẽ. Scan quá 0,30 giây trong chế độ thử tốc độ cao đưa lệnh về 0.

Để dùng giới hạn theo số đo thực tế, có thể thêm `~/smartcity-f2/smartcity_braking.json`. File cần các trường sau.

- `vehicle` là hostname của xe đã đo, ví dụ `jetracer-5`.
- `margin_m` là khoảng dự phòng sau khi dừng, tính bằng mét.
- `measurements` là danh sách cặp `[tốc độ lệnh m/s, quãng dừng đo được m]` theo tốc độ tăng dần. Bắt đầu ở mức đã đo không quá 0,30 m/s và có số đo tới mức muốn chạy.

Mỗi quãng dừng cần tính từ thời điểm LiDAR phát hiện điều kiện phanh tới khi xe đứng yên, gồm độ trễ phát hiện, điều khiển và quãng trôi. Lấy quãng dài nhất trong các lần đo tại cùng mức, với cấu hình xe sẽ dùng để thi. Tầm nhìn LiDAR dùng trong bộ điều khiển phải đủ cho quãng đó cộng khoảng dự phòng. Tham khảo [hướng dẫn đo phanh và tăng từng nấc](ban-giao-16-12.md#bước-3-đo-phanh-và-khoảng-lidar-đến-mũi-xe).

Bỏ chọn **Theo hướng tuyến F2** để thử riêng chế độ LiDAR tự chọn hướng né.

Thử cùng một tuyến với hai cấu hình và so thời gian, số lần dừng, đổi hướng và khoảng trống nhỏ nhất. Dùng bộ ghi `smartcity_record_jetracer5_speed.json` để kiểm tra lệnh và phản hồi motor.

## Đo sai số vị trí

Đặt xe đứng yên tại mốc đầu và căn hướng xe theo trục X đã đo. Bấm **Đặt gốc đo**. Tại mỗi mốc tiếp theo, dừng xe, nhập X/Y đo bằng thước theo trục tương đối và bấm **Ghi mốc**. Giao diện hiển thị sai số Euclid theo mét. Các mốc được ghi vào `logs/f2_reference_*.json`.

Để ghi một lượt F2 có camera, LiDAR, TF và bản đồ SLAM, bắt đầu ghi khi xe còn đứng yên rồi đợi dòng `Recording to ...`.

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
unset ROS_IP
export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311
cd ~/smartcity-f2
python3 record_run.py --preset smartcity_record_f2.json --label f2_map --duration 60
```

## Checklist thử trên sa bàn

| Bài thử | Cách thực hiện | Minh chứng và kết quả mong đợi |
|---|---|---|
| Cài bản mới và xem bản đồ | Khi xe online, đồng bộ code và notebook F2 mới, mở ROS và bảng F2. Đẩy xe bằng tay một đoạn ngắn khi đang STOP. | Bản đồ và mũi tên xe cập nhật đúng chiều, bản ghi cũ vẫn mở được. Ghi mã phiên bản nếu chạy thử. |
| Đo vị trí thật | Đặt gốc ở A. Đo X/Y và hướng tại A, sau cua B, trước giao lộ C. Ghi mốc ở hai lượt và khi quay về A. | Bag, `f2_reference_*.json`, ảnh mốc và số đo. Tính sai số ngang làn, sai số hướng và độ trôi khi quay về. |
| Theo hướng và qua cua | Chọn cùng tuyến có cua đầu và waypoint chồng nhau. Thử từ vị trí ban đầu rồi lệch ngang một khoảng đã đo. Bắt đầu ở 0,20 / 0,15 m/s. | Xe chuyển đoạn theo thứ tự, không dừng chỉ vì lệch nét vẽ. Giữ log `route_waypoint`, `route_target_heading_deg`, `route_progress_m` và `route_deviation_m`. |
| Né hộp và vật chắn kín | Lưu tuyến lúc đường trống. Thử hộp có khe trái, có khe phải và vật chắn kín. Đổi từng bố trí riêng. | Xe chọn khe khi đủ khoảng trống, giảm về mức né, tiếp tục đúng thứ tự đoạn. Với vật chắn kín, lệnh về 0. Ghi số lần chạm vạch, chạm vật hoặc can thiệp. |
| Dừng và lỗi cảm biến | Thử thời lượng, nút **Dừng node** và mất nguồn dữ liệu trong lượt quan sát hoặc khi kê bánh. | Log thể hiện nguyên nhân, lệnh về 0 và node kết thúc đúng thao tác. |
| Đo tốc độ và quãng dừng | Dùng thước và video đo tốc độ thật trên đoạn thoáng. Tăng từng nấc tới 0,80 m/s nếu bài thử trước đủ khoảng dừng. Sau đó lặp bài né với cùng bố trí. | Bảng tốc độ lệnh/thực, quãng dừng lớn nhất, khoảng trống nhỏ nhất và số can thiệp. Gắn bag đúng lượt. |
| Ghi thử toàn sa bàn | Ghi bag trước khi bắt đầu. Chạy một lượt với tuyến qua các khu muốn khảo sát, rồi phát lại trên laptop. | Xác nhận bag chứa `/scan`, `/tf`, `/map`, odometry, camera và lệnh lái. Hai lượt khác bố trí giúp tách vật di động khỏi các cấu trúc cố định. |
| Vạch camera | Thu ảnh nội tại, mốc sàn và bag có bản đồ khớp. Chạy hai lệnh trên PC rồi mở bản đồ lưu. | Sai số chiếu từ các mốc độc lập, ảnh chồng vạch trên đoạn thẳng/cua/giao lộ. Kiểm tra vùng mất quan sát và điểm phản sáng. |
| Dùng lại bản đồ và tuyến | Lưu map và tuyến, khởi động lại ROS, chọn gốc gần đúng, xem pose sau khớp rồi chạy quan sát. | Cùng file tuyến được dùng qua hai phiên, hướng xe khớp các mốc. Thử cả seed sai và kiểm tra xe không khởi chạy nếu chưa định vị. |

Mã nguồn hai tính năng đã có. Dữ liệu hiệu chuẩn camera của lần lắp hiện tại và phép đo định vị ngoài sa bàn vẫn cần thu trên xe.
