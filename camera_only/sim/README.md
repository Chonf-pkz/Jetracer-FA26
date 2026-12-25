# Smart City 3D và RL cho JetRacer

Mô phỏng chạy headless trên PC. File GLB mở được bằng trình xem glTF hoặc Blender qua **File → Import → glTF 2.0**. Scene xuất theo kịch bản, gồm mặt in, biển, khung và trạng thái đèn tại lúc reset, phòng xung quanh và mô hình xe. Gymnasium dùng chung hình học và cập nhật ảnh theo vị trí xe ở từng bước.

**Muốn kết quả gần xe thật thì dùng `config_jet5.json`.** `config.json` giữ số cũ cho các checkpoint đã train; camera, vạch qua đường và khung đèn trong đó sai so với xe 5. Mô phỏng có LiDAR và vách cho bài 3: [hướng dẫn và kết quả](../../docs/bai3-mo-phong.md).

## Chạy trên PC

Từ thư mục gốc repo, dùng Python 3.10 trở lên. Có thể dùng môi trường Python hiện tại nếu đã có PyTorch phù hợp.

```powershell
py -m pip install -r camera_only/sim/requirements.txt
py -m camera_only.sim scene --scenario a_right_signal --preview camera_only/sim/runs/scene-preview
py -m camera_only.sim smoke --frames camera_only/sim/runs/smoke-frames
py -m camera_only.sim train --steps 102400 --output camera_only/sim/runs/train
```

Lệnh train mặc định chạy CPU. Với bản PyTorch có CUDA, có thể chọn `--device cuda`. Tiếp tục học thêm 51.200 bước từ một checkpoint, sau đó chạy đánh giá riêng.

```powershell
py -m camera_only.sim train --resume camera_only/sim/runs/train/ppo_102400_final.zip --steps 51200 --output camera_only/sim/runs/train
py -m camera_only.sim evaluate --checkpoint camera_only/sim/runs/train/ppo_153600_final.zip --episodes 10
py -m camera_only.sim evaluate --reference --output camera_only/sim/runs/heldout-reference.json
```

Checkpoint PPO chứa policy, optimizer và số bước huấn luyện. Resume bắt đầu các episode mới và chạy tròn rollout nên số bước thực có thể lớn hơn mức yêu cầu. Tên file cuối phản ánh số bước thực. Dùng `py -m camera_only.sim --config <file.json> ...` để mở bản cấu hình khác. Đường dẫn SVG trong JSON tính từ thư mục chứa JSON. Dùng `--scenario` để xem hoặc chạy riêng một kịch bản. `train` chỉ chấp nhận kịch bản thuộc `train`, còn `evaluate` chỉ dùng nhóm `heldout`.

```python
from camera_only.sim.env import JetRacerEnv

env = JetRacerEnv(scenario="a_right_signal")
rgb, info = env.reset(seed=42)
rgb, reward, terminated, truncated, info = env.step([0.1, 0.5])
env.close()
```

Quan sát là RGB `uint8` H×W×3. Action gồm lái từ −1 (trái) đến +1 (phải), và ga từ 0 (dừng) đến 1 (tốc độ giới hạn). PPO `CnnPolicy` nhận ảnh. Tọa độ, tiến độ, trạng thái đèn và các bộ đếm chỉ vào phần thưởng, chẩn đoán, báo cáo và bộ điều khiển tham chiếu.

## Hình học từ SVG

Gốc ở góc trên trái của file. X tăng theo chiều ngang, Y tăng xuống trên mặt in, Z hướng lên. Mỗi đơn vị của `viewBox` là 1 mm theo `width="7000mm"` và `height="3000mm"`. Hai nút A và B có tâm lần lượt tại (2,5167 m, 1,5000 m) và (4,4833 m, 1,5000 m). Renderer lấy trực tiếp các cung, viền, vạch vàng, vạch qua đường và mốc K từ các lớp bản in. Khoảng cách mép đường và chạm vạch lấy từ chính mặt nạ SVG. Nếu dùng cùng bố cục với file thiếu đơn vị, điền `board_width_override_m` bằng chiều dài đo được để đổi tỷ lệ đồng nhất.

| Hạng mục | Kích thước trong file |
| --- | --- |
| Mặt in | 7,000 × 3,000 m |
| Đường vòng màu đen | 0,600 m, gồm vạch tim 0,030 m và hai làn thông thủy 0,285 m |
| Đường nhánh màu đen và ô giao lộ | 0,400 m và 0,400 × 0,400 m |
| Viền trắng | 0,050 m |
| Cung góc đường vòng | R 0,850 m ở mép đen ngoài, R 0,250 m ở mép đen trong |
| Vạch vàng | 0,090 × 0,030 m, khoảng hở danh định 0,180 m |
| Hình sọc qua đường | Sọc 0,300 × 0,040 m, khe 0,060 m |

Lớp `Stop bars` thực tế rỗng dù phần mô tả SVG đề cập vạch dừng. Mô phỏng đặt mặt phẳng kiểm tra đèn mặc định cách tâm giao lộ 0,55 m trước hướng tiếp cận, gần cạnh đầu dãy vạch qua đường ở các hướng mặc định. Sửa trong `stop_offset_m` của từng kịch bản. Lớp SVG thiết bị rời chỉ là tham chiếu vị trí. Biển 3D dùng mặt tròn viền trắng, trụ gỗ và đế vuông theo ảnh. Biển cấm là đĩa đỏ có gạch trắng ngang.

## Kịch bản và hiệu chuẩn

[config.json](config.json) chứa các nhóm tham số.

- `scenarios` có bốn kịch bản train và bốn held-out. Các đường nhánh 40 cm dùng tuyến một chiều. Đường vòng hỗ trợ `lane_mode` một chiều (`one_way`) hoặc hai chiều (`two_way`) và hướng tiếp cận từ đông hoặc tây. Trong chế độ một chiều, vạch vàng của đường vòng mặc định ẩn. `show_yellow` cho phép ghi đè cách hiển thị.
- `turn` đặt biển bắt buộc đi thẳng, trái hoặc phải. `forbidden` đặt biển cấm vào tại một nhánh khác. `sign_offset_m` thay khoảng cách biển bắt buộc tới giao lộ. `extra_signs` nhận danh sách `[loại, x_m, y_m, hướng_tiếp_cận_độ]`. Giữ biển bắt buộc phù hợp với tuyến khi tạo kịch bản để policy suy ra đích từ ảnh.
- `signal_offset_s` bật khung đèn của kịch bản. `gantry_offset_m` dịch vị trí cả khung và `signal_phases` thay thứ tự hoặc thời lượng pha. Khung có đèn tròn đơn cho từng hướng, đặt lệch phải từ góc xe tới. Đoạn video tĩnh cho thấy đèn đỏ chuyển tắt khoảng 28,4 s và bật xanh khoảng 30,4 s. Chu kỳ mặc định đỏ 12 s, tắt 2 s, xanh 10 s. Thời lượng đỏ và xanh là giá trị tạm.
- `lighting` đặt độ sáng toàn ảnh. `glare` gồm các vùng `[x_m, y_m, bán_kính_x_m, bán_kính_y_m, cường_độ]` trên mặt sàn. `clutter` nhận các hộp `[x_m, y_m, dài_m, rộng_m, cao_m, [R,G,B]]` để đổi bối cảnh ngoài sa bàn.
- `vehicle` dùng mô hình bicycle với footprint dài 0,250 m, rộng 0,180 m, chiều dài cơ sở tạm 0,180 m và bán kính quay trục sau 0,42 m từ nhật ký đo trong repo. Giá trị tương đương của góc lái tối đa khoảng 23°. Động cơ lên và hạ tốc theo đáp ứng bậc nhất. Lái có trễ lệnh 0,10 s và hằng số đáp ứng 0,10 s. Chiều dài cơ sở, vị trí trục sau trong footprint, tốc độ trần và độ trễ cần đo lại trên xe-5. [Nhật ký số đo của repo](../../docs/smartcity-nhat-ky-chay.md)
- `camera` mặc định RGB 160×90, cao 0,17 m, cách tâm trục sau 0,19 m về phía trước, chúi 6°, FOV ngang 78°. Đây là giá trị khởi điểm từ so sánh bố cục ảnh. Có thể nhập bộ `[fx/W, fy/H, cx/W, cy/H]` và distortion OpenCV `[k1,k2,p1,p2,k3]` cho đúng chế độ capture. Waveshare công bố bản ROS Kit dùng IMX219 3280×2464 và ghi FOV danh định 160°. Cần xác nhận module của xe-5, crop và hiệu chuẩn trên ảnh đầu vào thực tế. [Waveshare JetRacer ROS AI Kit](https://www.waveshare.com/product/robotics/mobile-robots/jetracer-ros-ai-kit.htm)
- `sign` và `signal` cho chỉnh kích thước ước lượng. Hai ảnh đặt biển trên ô K4-4 cho đường kính mặt biển khoảng 10–11 cm và chân đế khoảng 8–10 cm mỗi cạnh. Mô hình dùng đường kính 10,3 cm, tâm cao 10,8 cm, đỉnh cao khoảng 16 cm, đế vuông 9 cm, tấm và đế dày khoảng 5 mm. Áp dụng cùng cỡ cho bốn loại biển dựa vào bộ ảnh. Cột khung đèn cao 0,39 m và tâm đèn cao 0,29 m. Hình học, vật liệu in và độ phản sáng còn cần đối chiếu dưới ánh sáng phòng thi.

Trước khi train dài, đối chiếu ảnh ở `runs/smoke-frames` với ảnh trên xe. Đo chiều cao và vị trí tâm quang học so với trục sau, sau đó đặt các mốc ngang ở hai khoảng cách đã biết để kiểm tra góc chúi, FOV và tỷ lệ pixel. Dùng cùng crop RGB khi đo và khi chạy policy. Hai ảnh hiện có minh họa bố cục mặt sàn và độ chói, với vị trí xe và vị trí biển khác nhau.

### Ước lượng biển từ hai ảnh K4-4

Dùng ô gạch chéo K4-4 trong SVG làm chuẩn 366,7 × 400 mm. Nắn phối cảnh ảnh theo các góc trong của ô rồi lấy khoảng cách hai mép đĩa theo hai trục. Ảnh thứ nhất cho 99–104 mm, khoảng cách từ mặt trên đế đến tâm biển khoảng 103 mm và một cạnh đế khoảng 85 mm. Ảnh thứ hai cho đường kính khoảng 111–112 mm, tâm so với mặt trên đế khoảng 120 mm và một cạnh đế khoảng 93 mm. Góc dưới trái của ô trong ảnh thứ hai được ngoại suy từ hai mép nên độ chắc thấp hơn. Mặt biển và tấm in có thể lệch mặt phẳng một chút. Chọn giá trị gần ảnh thứ nhất, làm tròn đế thành 90 mm. Độ dày và bề rộng thanh gỗ là ước lượng phụ từ ảnh.

## Train với góc gá camera thay đổi

`train` mặc định lấy một góc gá tại mỗi lần reset và giữ nguyên trong cả lượt. Biên độ mặc định quanh cấu hình cơ sở là chúi −6° đến +7°, xoay trái/phải ±8°, nghiêng ±5°. Xác suất lấy đúng góc cơ sở là 12,5%. Các khoảng và xác suất nằm trong `camera_mount`. Log `episodes-*.monitor.csv` ghi góc thực dùng cho mỗi lượt kết thúc. Dùng `--camera-profile nominal` để chạy đối chứng với cùng một góc.

```powershell
py -m camera_only.sim train --steps 8192 --checkpoint-every 2048 --output camera_only/sim/runs/mount-training
py -m camera_only.sim evaluate --checkpoint camera_only/sim/runs/mount-training/ppo_8192_final.zip --all-camera-profiles --episodes 3 --output camera_only/sim/runs/mount-heldout.json
```

Đánh giá dùng cùng seed cho mỗi kịch bản qua năm cấu hình gồm góc chuẩn, hai góc chúi và hai tổ hợp xoay/nghiêng. Có thể chọn một hoặc nhiều cấu hình bằng `--camera-profile pitch_up --camera-profile left_lean`. JSON có kết quả theo từng góc và theo từng cặp góc–kịch bản. `clean_completions` đếm các lượt hoàn thành với đủ bốn chỉ số lỗi bằng 0.

## Giai đoạn PPO chỉ học lái

Dùng `--steering-stage` để huấn luyện một action lái. Ga và dừng chờ đèn trong chế độ này do bộ tham chiếu của simulator điều khiển. Policy vẫn nhận ảnh RGB và giữ ngẫu nhiên hóa góc gá theo lượt. Lúc bắt đầu train mới, CNN được khởi tạo bằng các cặp ảnh ảo và góc lái của bộ tham chiếu, lấy trên tuyến train với sai lệch ngang và sai lệch hướng. PPO sau đó học từ các lượt chạy khép kín. Ảnh và trọng số MobileNetV3-Small từ xe thật được giữ nguyên.

```powershell
$run = "camera_only/sim/runs/steering-$(Get-Date -Format yyyyMMdd-HHmmss)"
py -m camera_only.sim train --steering-stage --steps 6144 --checkpoint-every 2048 --output $run
py -m camera_only.sim evaluate --steering-stage --checkpoint "$run/ppo_6144_final.zip" --all-camera-profiles --episodes 3 --output "$run/heldout.json"
```

Checkpoint `steering_warm_start.zip` ghi mốc sau học từ bộ tham chiếu và trước PPO. Khi resume, dùng `train --steering-stage --resume <checkpoint.zip>` với checkpoint một action và thư mục mới. Checkpoint hai action ở giai đoạn trước có action space khác. Mặc định stage tập trên bốn tuyến, gồm đường nhánh thẳng và các cua vòng ngoài ở cả hai chiều rẽ. Hai tuyến giữ riêng là `b_straight_glare` và `north_outer_west`. Mỗi checkpoint có thể được chấm ở năm góc gá cố định bằng `--all-camera-profiles`. Đoạn này kiểm tra bám làn, với ga và đèn do bộ tham chiếu xử lý.

### Train phục hồi làn từ checkpoint có sẵn

`--recover-lane` yêu cầu `--steering-stage --resume` với checkpoint PPO một action. Bộ sinh dùng bốn tuyến train, tạo ảnh tại các vị trí dịch ngang, lệch hướng thân và thay góc gá độc lập, sau đó lấy thêm ảnh dọc các rollout của checkpoint cũ để gắn nhãn góc lái phục hồi bằng bộ tham chiếu. Các tuyến giữ riêng không có trong tập sinh. Bộ dữ liệu `recovery-training-data.npz` có RGB 160×90, nhãn lái, sai lệch ngang và hướng, góc camera, tên tuyến và nguồn của từng mẫu.

```powershell
$run = "camera_only/sim/runs/recovery-$(Get-Date -Format yyyyMMdd-HHmmss)"
$before = 'camera_only/sim/runs/steering-20261222-003350/ppo_6144_final.zip'
py -m camera_only.sim train --steering-stage --recover-lane --resume $before --steps 4096 --seed 733 --device cuda --output $run
py -m camera_only.sim evaluate --steering-stage --checkpoint "$run/ppo_10240_final.zip" --all-camera-profiles --episodes 3 --seed 1201 --output "$run/heldout-after.json"
```

Biên góc dùng cho lượt phục hồi nằm ở `steering_stage.recovery_offsets_deg`. CNN học nhãn mô phỏng trước, lưu `recovery_before_ppo.zip`, rồi tiếp tục PPO với số bước tích lũy từ checkpoint đã nạp. Ga và dừng đèn tiếp tục do bộ tham chiếu xử lý. Dùng cùng hai tuyến, năm cấu hình camera và seed để đối chiếu. [Kết quả và video của lượt hiện tại](RESULTS.md)

## Đọc kết quả

`smoke` dùng bộ điều khiển bám tuyến đọc trạng thái mô phỏng để xác minh từng kịch bản. `evaluate` xuất JSON gồm tổng theo nhóm, theo kịch bản và từng episode với seed, thời gian, tiến độ và bộ đếm. `completed` ghi hoàn thành hình học của tuyến, còn một lượt sạch cần cả bốn bộ đếm lỗi bằng 0.

- `wrong_branch` khi trục sau đi qua cổng của một nhánh khác sau giao lộ.
- `line_contacts` đếm các lần mới chạm mép trắng hoặc vạch vàng ở đường vòng hai chiều. Sọc qua đường và vạch dừng được phép cắt theo tuyến.
- `collisions` khi footprint giao với đế biển, chân khung đèn, vật thể đặc hoặc vượt ra ngoài tấm in. Va chạm kết thúc lượt. Xe không bật nảy.
- `red_lights` khi mũi footprint vượt mặt phẳng dừng lúc đỏ. Lượt tiếp tục để đo độc lập việc hoàn thành tuyến. Bộ tham chiếu đợi đèn xanh trong cả pha tắt.

Chạy kiểm thử hồi quy bằng `py -m pytest -q camera_only/sim/test_env.py` sau khi cài `pytest`. Báo cáo chạy thử ở [kết quả kiểm tra](RESULTS.md).

