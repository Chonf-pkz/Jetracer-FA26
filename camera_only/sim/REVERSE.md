# Đọc lại biển khi lùi trong mô phỏng JetRacer 5

Chạy từ thư mục gốc repo. Dùng môi trường Python của simulator. Trên PC hiện tại các thư viện nằm trong `.local/camera-sim-deps`. Tạo thư mục mới cho mỗi lượt train để giữ nguyên checkpoint cũ.

```powershell
$env:PYTHONPATH = (Resolve-Path .local/camera-sim-deps).Path
$run = "camera_only/sim/runs/reverse-$(Get-Date -Format yyyyMMdd-HHmmss)"
py -B -m camera_only.sim.reverse_rl train $run --resume camera_only/sim/runs/jet5-cem-01/policy.json --seed 7500 --seeds 10
py -B -m camera_only.sim.reverse_rl evaluate $run --seed 9100 --name baseline --baseline
py -B -m camera_only.sim.reverse_rl evaluate $run --seed 9100 --name paired
py -B -m camera_only.sim.reverse_rl evaluate $run --seed 11300 --random --seeds 10 --name unseen
py -B -m camera_only.sim.reverse_rl preview $run --name paired
py -B -m pytest -q camera_only/sim/test_env.py camera_only/sim/test_options_rl.py camera_only/sim/test_junction.py
```

## Cách hoạt động

- `JunctionEnv` thêm ga âm cho bài giao lộ. Các môi trường PPO trước giữ nguyên không gian hành động. Xe bắt đầu ở vị trí chuẩn cách tâm giao lộ 1,23 m, đứng yên và thẳng làn. Ảnh RGB 320 × 180. Thời gian mô phỏng mỗi bước 0,1 s, có độ trễ và quán tính của động cơ.
- Vị trí biển được lấy mẫu theo hai trục trong hệ tọa độ của camera ban đầu. Nhóm `visible` cách trước 59–66 cm và lệch phải 26–30 cm. Nhóm `edge` cách trước 25,5–32,5 cm và lệch phải 33–40,5 cm. Nhóm `post` cách trước 45,5–53 cm và lệch phải 43–46,5 cm, có tấm chắn 3D cố định giữa xe và biển. Nhãn nhóm mô tả cách dựng cảnh. Trạng thái đọc được hay chưa do ảnh thực tế ở mỗi bước quyết định.
- Giữ phần lái tiến của checkpoint CEM. Fitted Q iteration chạy 24 vòng trên các điểm quan sát sau mỗi đoạn lùi, 90 lượt train ở giao lộ A. Trạng thái gồm chưa thấy biển, cắt mép, thấy một phần và đọc được. Hành động gồm dừng để đọc hoặc lùi 1, 2, 4 đoạn. Mỗi đoạn tương ứng 4 bước ga −0,40, khoảng 7,2 cm. Thưởng đọc đúng, phạt đoán sai, lùi dài hoặc lùi khi biển đã rõ. Lúc học, hành động dài được xấp xỉ từ các lần dừng ngắn. Lúc chấm, xe chạy lệnh liên tục theo thời lượng đã chọn, thả ga 0,9 giây rồi quan sát lại.
- Cần xác nhận cùng hướng trong hai ảnh khi dừng. Tổng giới hạn 9 đoạn, tối đa khoảng 64,8 cm. Nếu chưa chắc hướng sau khi hết lượt, xe dừng. Khi thấy đỏ, xe đợi hai ảnh xanh trước khi tiến. Bộ chặn lùi kiểm tra hình học phía sau bằng dữ liệu mô phỏng. Đây là giả định có thông tin khoảng trống phía sau, camera trước trên xe thật không cung cấp thông tin này.
- Khi đánh giá, chạy đủ vật lý, chỉ kết xuất ảnh cần cho quyết định. Hai video kết xuất mọi bước. `post.mp4` dùng góc chuẩn khi rẽ phải và `edge.mp4` dùng góc nghiêng trái ở giao lộ có đèn khi rẽ trái.
- Kết quả giới hạn ở giao lộ đã biết có biển chỉ hướng. Nhận diện sử dụng hình học và màu trên ảnh ảo. Sau khi chọn hướng, điều khiển tiến ước lượng quãng đường từ ga. Chưa đánh giá việc phát hiện giao lộ tự do, lệch tư thế xe sau cua, rung, trượt hoặc chạy đường dài. Không dùng checkpoint này để cấp lệnh motor thật.
