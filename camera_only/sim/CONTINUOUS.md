# Chạy liên tục qua nhiều giao lộ

## Môi trường

Mỗi lượt bắt đầu một lần. Xe đi qua toàn bộ giao lộ trên một bản đồ, với cùng vị trí, hướng, tốc độ, hàng đợi lệnh lái và đồng hồ động lực học liên tục. Bộ kiểm thử giới hạn dịch chuyển mỗi bước con theo vận tốc tối đa. Góc lái bị trễ và có quán tính, mô phỏng 40 Hz với lệnh điều khiển ở 10 Hz.

* `svg` dùng chính bản vẽ 7 × 3 m. Xe vào nhánh dọc, rẽ ở A rồi tới B, hoặc B rồi A. Bài này kiểm tra hai giao lộ phía trong, không đi hết vòng ngoài.
* `1.76` là đường thử tổng hợp lặp lại hình học giao lộ một chiều rộng 40 cm. Bốn nút cách nhau 1,76 m. Có ít nhất ba lần rẽ. Bản đồ train dài dùng khoảng cách 1,80 m. Hướng rẽ xác định cách đặt biển trước lượt chạy.
* Lệch lái cố định hai dấu 0,9–2,4 độ. Độ trượt biến thiên theo thời gian với mức hụt vận tốc đỉnh 7–17%, hụt độ cong tỷ lệ theo trượt và góc trượt ngang danh nghĩa 2–5 độ khi cua. Chói sáng giả lập bằng vùng trắng trên ảnh với độ pha trộn cực đại 48–78%. Đây là thông số thử do người xây dựng mô phỏng chọn, chưa đo trên xe 5. Mỗi lượt có nhiễu ban đầu về góc và độ lệch ngang.
* Mỗi nút có biển hướng. Vị trí biển thay đổi. Xe phải nhận cùng hướng trên hai ảnh, ghi nhớ qua đoạn lùi và phanh. Các bài này chưa có pha đèn, biển cấm, vật cản di chuyển hoặc giao lộ không đặt biển.

## Thông tin đầu vào và giới hạn

Xe biết hình học sa bàn, bước lưới, hướng và vị trí xuất phát danh nghĩa, số nút, thông số camera. Thuật toán căn chỉnh cạnh vạch in trong ảnh với bản đồ và tích phân lệnh đã gửi. Góc rẽ lấy từ ảnh. Tọa độ thật chỉ dùng để dựng hình, chấm điểm, vẽ video và chặn lùi nếu không đủ khoảng trống phía sau. Khi lùi, bộ chặn này giả định biết hình học phía sau. Không dùng mã này để chạy động cơ trên xe thật.

Bộ đọc mũi tên dựa vào màu và hình dạng của biển ảo. Không dùng trọng số MobileNet hoặc YOLO của xe thật. Tái sử dụng bảng quyết định lùi từ jet5-reverse-03. Thay các xung lái tiến bằng điều khiển bám quỹ đạo pure pursuit có phản hồi ảnh. Cross-Entropy Method tối ưu sáu tham số theo điểm cả lượt, gồm tầm nhìn trước, bù trễ, hệ số hiệu chỉnh vị trí, ga thẳng, ga cua và bán kính mục tiêu. Điểm thưởng dựa trên số nút qua đúng, về đích và hoàn thành sạch. Phạt sai hướng, chạm vạch, va chạm, lệch tuyến, thời gian và quãng lùi.

Hai đợt tìm kiếm gồm 160 và 54 lượt ứng viên. Đợt đầu dùng bản xử lý chói và ghi nhớ biển cũ. Sau khi sửa, đợt tiếp theo bắt đầu từ trung bình nhóm ứng viên tốt của đợt trước. File selection.json lưu đánh giá chọn checkpoint. Train và bài nhanh dùng phép chiếu trực tiếp nền đường cho căn chỉnh, dựng ảnh RGB khi cần đọc biển. Báo cáo chính chấm bằng ảnh RGB đầy đủ ở mọi bước, gồm cả vật thể 3D.

## Chạy lại

Thực thi trong thư mục gốc repo bằng Python có các thư viện trong requirements.txt của simulator. Trên máy phát triển có thể dùng đường dẫn cục bộ dưới đây. Đổi tên các báo cáo nếu chạy lại vì log được tạo mới.

```powershell
$env:PYTHONPATH = (Resolve-Path .local/camera-sim-deps).Path
$run = 'camera_only/sim/runs/jet5-continuous-03'
py -B -m camera_only.sim.fit_continuous evaluate $run --track svg --tag svg-repeat --seed 21100 --count 15 --full
py -B -m camera_only.sim.fit_continuous evaluate $run --track 1.76 --tag grid-repeat --seed 22200 --count 15 --full
py -B -m camera_only.sim.replay_continuous $run grid-repeat --seed 22204
py -B -m camera_only.sim.fit_continuous refine camera_only/sim/runs/continuous-new --previous camera_only/sim/runs/jet5-continuous-02
py -B -m pytest -q camera_only/sim/test_continuous.py camera_only/sim/test_junction.py camera_only/sim/test_options_rl.py camera_only/sim/test_env.py
```

Ở video, đường vàng trên bản đồ nhỏ biểu diễn quỹ đạo đã đi. Dấu xanh dương là vị trí biển. Mũi xe có đoạn đỏ. Cột Read liệt kê lần lượt các hướng đã nhận. Giá trị Slip là biên độ trượt đỉnh của lượt. File JSON lưu seed, từng lựa chọn hướng và khoảng cách ước tính lúc xác nhận biển. Quãng lùi là tổng tích lũy trên toàn tuyến.
