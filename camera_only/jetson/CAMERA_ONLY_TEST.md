# Chạy thử Camera-only trên jetracer-2

Cài gói vào ~/Dekisugi. Trong Terminal của Jetson, chạy python3 build_camera_v4.py. Gói dùng hai engine camera_v4 đã build nếu chúng khớp với model.

Phép chiếu BEV khử méo bằng CameraInfo 640×480 của jetracer-2 trong hai bag đã ghi. Khi đổi camera hoặc chế độ khung hình, dùng thông số CameraInfo tương ứng. Khi đổi góc gá của cùng camera, vẫn cần căn lại bốn mốc. Bộ bám dùng viền cam theo từng dải và giảm khoảng nhìn trước ở cua. Gói hiện dùng bố trí một làn giữa hai viền cam. Sa bàn thi có vạch phân cách cần thêm kiểm tra thực tế để lấy tim làn phải.

## Xem preview và kiểm tra góc camera

1. Tắt LiDAR, dừng WASD, SpeedTrack và phiên F2 đang giữ camera hoặc điều khiển xe. Mở live_inference_camera_only_v2.ipynb, chạy cell và bấm **Bật camera**.
2. Đặt xe ngay ngắn trên đoạn thẳng rộng 60 cm. Từ tâm trục sau, đặt hai cặp mốc trên mặt sàn ở 32 cm và 82 cm phía trước. Bên trái và phải của mỗi cặp cách tim xe 30 cm. Bật **Mốc căn góc camera**. Bốn dấu vàng cần nằm trên bốn mốc. Khi lệch, cập nhật image_points trong models/camera_v4/camera_ground.json theo thứ tự trái gần, phải gần, phải xa, trái xa. Mỗi cặp là [x/640, y/480]. Mốc mặc định được ước lượng từ camera trong bag. Đo lại wheelbase_m nếu trục trước và trục sau cách nhau khác 18 cm. Restart kernel để nạp cấu hình mới.
3. Đẩy xe qua đoạn thẳng, góc cua và giao lộ. Kiểm tra đường xanh qua đúng làn và nhánh trên ảnh trùng với biển có liên quan. Nếu sắp tới mép hoặc sai nhánh, dừng để xem lại camera và log. Sau đó tắt preview và shutdown kernel để trả CSI.

## Thử động cơ ở tốc độ thấp

Chạy trong Terminal của Jetson khi xe trên phần đường trống. Dùng Ctrl+C để dừng.

    cd ~/Dekisugi
    python3 camera_drive_test.py --drive --camera-checked --speed 0.12

Mức 0.12 là giá trị lệnh ROS theo m/s. Chương trình chỉ mở CSI, nạp TensorRT và dùng node motor /jetracer với /cmd_vel. Khi thiếu quỹ đạo, chưa rõ nhánh, hết nhánh hợp lệ hoặc ảnh hết hạn, lệnh ga về 0. Khi tiến trình xử lý hết hạn, cầu nối ROS ngừng điều khiển và cần chạy lại. Nếu bỏ --drive, lệnh chỉ chạy quan sát từ terminal. Log của lượt chạy nằm trong records/camera_only_*/decisions.jsonl và motor.log.

Ảnh chứa vật ở phía sau nằm ngoài vùng quan sát. Bản thử hiện chỉ chạy tiến. Hai bag là phát lại từ xe lái tay và không phản ứng với lệnh mới. Chỉ dùng kết quả phát lại để kiểm tra đầu vào và quyết định.
