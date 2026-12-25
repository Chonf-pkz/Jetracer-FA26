# Camera Smart City trên `jetracer-3`

Pipeline chạy nhận diện trên xe và ghi JPEG chưa vẽ overlay theo session. PC nhận mẫu trong lúc thu, xuất dữ liệu để gán nhãn, rồi train mô hình biển báo. Cơ chế lưu cục bộ, gửi nền, xác nhận và gửi lại lấy ý tưởng tổ chức từ chat RL và [ReLoD](https://arxiv.org/abs/2210.02317).

## Sa bàn mới và thay đổi góc camera

Ảnh từ xe-3 ngày 17/12 cho thấy vạch mép đỏ, vạch sang đường trắng và biển mũi tên thẳng. Bộ lọc màu báo có cặp mép ở 3/4 ảnh, nhưng overlay cho thấy đường kết quả bám vào vùng phản sáng và mép lối bên cạnh. Kết quả đó chỉ dùng để đối chiếu. Bốn ảnh gốc được lưu trên `jetracer-3` ở `~/camera3_calibration/new-track-20261217-012755.zip`.

- **Làn đường.** Gán mask PNG nhị phân cho phần làn xe được phép đi, kể cả khi có nhiều lối sát nhau. Dùng MobileNetV3/Lite R-ASPP để xuất mask và tìm hai biên. Gán riêng ảnh không nhìn rõ làn hoặc nút giao chưa chọn nhánh, giữ ví dụ nền phản sáng và vạch sang đường. Khi chỉ có một hành lang trong ảnh, mask tô mặt đường hữu ích để đối chiếu. Các đường hai chiều cần nhãn đúng nửa đường xe được đi. [MobileNetV3 LR-ASPP](https://docs.pytorch.org/vision/main/models/lraspp.html)
- **Góc camera.** Ghi các vị trí lắp và góc thực tế, bao gồm vài góc ít dùng. Dùng `--camera-pose-id` và `--environment-id` khi thu. Tách nguyên lượt theo góc lắp và phòng/ánh sáng, giữ riêng ít nhất một góc và một môi trường cho test. Augmentation hỗ trợ thay đổi nhỏ. Ảnh gốc cần bao phủ độ nghiêng, độ cao camera và độ chói thực tế. Khi thay đổi camera, phép chiếu mặt sàn phải được cập nhật. Có thể chụp bảng chuẩn ở đầu lượt hoặc dùng các mốc có tọa độ tương đối với xe để lấy phép chiếu mới. Kiểm tra sai số ở các điểm không dùng để fit. Camera lệch góc mà không có hiệu chỉnh đúng thì dữ liệu không đủ để suy ra khoảng hở bằng mét. [OpenCV homography](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html)
- **Biển và đèn.** Thu cả mặt trước, mặt sau, góc nghiêng, biển lối bên cạnh, nhiều khoảng cách và thay đổi vị trí nền. Giữ riêng việc gán biển vào làn đang chạy. Biển hướng `left`, `right` hoặc `straight` chọn nhánh tương ứng từ hành lang đã kiểm chứng. Vạch sang đường và vạch dừng là các nhãn riêng. Khi lắp đèn, thu `light_red`, `light_yellow`, `light_green` trên xe cả lúc đèn đổi và khi có ánh sáng mạnh.

Chuẩn bị `train/images`, `train/masks`, `val/images`, `val/masks`. Mỗi mask là PNG cùng tên gốc với ảnh và cùng kích thước. Nền dùng 0, vùng được phép đi dùng 255. Giữ `test/` ngoài quá trình chọn mô hình.

```powershell
python -m src.camera_train_lane --data E:/datasets/smartcity-lane --output checkpoints/smartcity_lane.onnx
python -m src.camera_perception --source E:/datasets/smartcity-lane/test/images --lane-model checkpoints/smartcity_lane.onnx --log eval_results/camera/lane-test.jsonl --preview
```

### Kiểm tra quyết định lái theo video

Thêm `--drive-config` để ghi `drive_shadow` vào log. File cấu hình gồm `camera_pose_id`, `image_points` chuẩn hóa, `ground_points_m` là cặp tọa độ phải/trước tính từ trục bánh sau, `max_calibration_error_m` và nhóm `vehicle`. Cần ít nhất sáu cặp mốc trải trên mặt sàn. Hai mốc cuối dùng để kiểm tra sai số. Đo xe và phản ứng phanh tại từng mức tốc độ trước khi chọn giới hạn. Các trường trong `vehicle` được liệt kê trong `GroundPlanner.PARAMETERS`.

File `--rules-input` có một JSON mỗi dòng theo `frame_id`, ví dụ một xe tới biển rẽ phải và đã xác định nhánh phải thuộc làn của xe.

```json
{"frame_id":42,"camera_pose_id":"mount-a","ego_lane":true,"required_direction":"right","corridor_direction":"right","speed_limit_mps":0.15}
```

`rules-input` là nhãn replay đã xác minh để kiểm thử quyết định. Đầu ra hộp biển và mask chưa tự gán biển cho đúng làn hoặc chọn nhánh. Với STOP hoặc đèn yêu cầu dừng, cung cấp `distance_to_stop_m` từ mũi xe. `stop_completed` đến từ lần xác nhận xe đã đứng yên. Khi đèn đang áp dụng mà chưa xác nhận xanh, xe phải giữ khả năng dừng trước vạch. Khi thiếu đường hợp lệ hoặc pose phù hợp, tốc độ đề xuất là 0.

Để thử đề xuất lùi trong replay, thêm `reverse_recovery` vào file `--drive-config`. Ví dụ dùng `{"speed_mps":0.08,"distance_m":0.08,"rear_margin_m":0.12,"timeout_s":1.5,"max_sensor_age_s":0.25}` cho một phép thử. Các số trong ví dụ là giới hạn của replay. Một lần lùi đi thẳng, dừng khi đạt quãng đường hoặc hết thời gian, và không lặp lại cùng `encounter_id`.

- Gắn `corner_confirmed=true` cho cua đã xác định để thử lùi khi cung tiến quá chật. Với biển khuất, gắn cả `sign_expected=true` và `sign_occluded=true` cho biển thuộc làn xe. Detector không thấy biển ở một khung chưa đủ để gắn hai nhãn này.
- Mỗi dòng có thể mang đối tượng `reverse` với `encounter_id`, `time_s`, `speed_mps`, `odometry_m`, `odometry_age_s`, `scan_age_s`, `rear_clear_m` và `rear_corridor_confirmed`. `odometry_m` là dịch chuyển dọc có dấu, giảm khi lùi. Khoảng trống sau tính từ đuôi xe trên toàn bề rộng hành lang. Cần xác nhận hành lang bằng dữ liệu LiDAR đã kiểm vùng mù.
- Sau khi dừng, dùng `reverse.recheck_complete=true` ở khung mới để cho phép xét lại lệnh tiến. Với biển khuất, khi đọc lại được biển thì gắn `sign_confirmed=true` cùng hướng hoặc hạn chế đã xác minh. Chế độ này chỉ ghi đề xuất `drive_shadow` và chưa nối với motor.

Tốc độ đề xuất là giới hạn thấp nhất theo độ cong, vùng trống đã quan sát, khoảng phanh, giới hạn biển và giới hạn cơ khí. Khoảng hở là ước lượng từ các góc thân xe dọc theo cung lái. Vùng sát gầm chưa thấy trong ảnh dùng tiết diện gần nhất đến giới hạn cấu hình. Đánh giá tốc độ bằng thời gian vòng hợp lệ, số lần chạm vạch, số lần dừng thiếu hoặc vượt vạch, cùng khoảng hở nhỏ nhất. [Pure Pursuit](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm)

## Nhận diện

| Đầu ra | Cách xử lý |
| --- | --- |
| `lane` | Với sa bàn mẫu chưa có vạch chia làn, cấu hình `surface_hsv` để tìm vùng mặt đường liền với điểm tham chiếu trước xe. `geometry=road_surface` cho biết biên trái/phải là mép mặt đường. `center_error` là độ lệch tới tâm hành lang theo bề rộng ảnh, dương về bên phải. Chế độ `lane_markings` phục vụ sa bàn có vạch mép hoặc vạch làn nhìn thấy. |
| `signs` | Fine-tune YOLOv8n trên biển thật. Detector trả lớp, điểm và hộp giới hạn trong tọa độ ảnh gốc. `null` nghĩa là bộ nhận diện chưa chạy ở frame đó. `[]` là đã chạy và không tìm thấy biển trên ngưỡng. |
| `direction_ahead` | Xác nhận biển hoặc ký hiệu mặt đường đã gán nhãn `road_one_way` hay `road_two_way` qua ba lần quan sát liên tiếp với hộp giới hạn nhất quán. Thiếu, mâu thuẫn hoặc quá hạn 0,8 giây thì trả `unknown`. |
| `road_direction` | Mặc định `unknown`. Chỉ dùng `--direction-scope current` khi nhãn đã được xác minh là chỉ **đoạn xe đang chạy**. Biển `no_entry`, mũi tên `straight` và vạch giữa đều có ngữ nghĩa riêng. |

Sa bàn mẫu đang dùng chưa có vạch chia làn. Biên mặt đường xác định hành lang có thể đi. Để giữ đúng phía trên đoạn hai chiều, cần xác nhận luật và bề rộng có thể đi của đoạn đó trước khi tạo quỹ đạo. Tài liệu Smart City của đội mô tả sơ đồ thi là lưới đường hai chiều và liệt kê STOP, giới hạn tốc độ, rẽ trái, rẽ phải, đi thẳng, cấm đi ngược chiều và người đi bộ. Khi ảnh không có dấu hiệu phân biệt chiều lưu thông, camera trả `unknown`. [Ngữ cảnh Smart City của đội](../../docs/smartcity-project-context.md) · [OpenCV HSV](https://docs.opencv.org/4.x/da/d97/tutorial_threshold_inRange.html) · [YOLOv8](https://docs.ultralytics.com/models/yolov8)

## Ghi dữ liệu trực tiếp về PC

Từ PowerShell tại thư mục repo, đăng nhập và chép công cụ lên xe mới. Dùng phiên SSH được cấp quyền cho `jetson@jetracer-3`.

```powershell
ssh jetson@jetracer-3 'mkdir -p ~/camera-smartcity/src'
$files = @('src/__init__.py', 'src/camera_input.py', 'src/camera_lane.py', 'src/camera_signs.py', 'src/camera_perception.py', 'src/camera_record.py', 'src/camera_drive.py')
scp @files jetson@jetracer-3:camera-smartcity/src/
```

Mở bộ nhận trên PC và giữ cửa sổ chạy.

```powershell
python -m src.camera_record serve --database eval_results/camera/received.sqlite
```

Ở cửa sổ PowerShell thứ hai, mở tunnel từ Jetson về bộ nhận trên PC.

```powershell
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -R 127.0.0.1:8765:127.0.0.1:8765 jetson@jetracer-3
```

Trong cửa sổ thứ ba, đăng nhập vào xe. Nếu xe đã chạy ROS Melodic và node camera, kiểm tra topic ảnh. Dùng master hiện có trên xe.

```bash
cd ~/camera-smartcity
source /opt/ros/melodic/setup.bash
rostopic type /csi_cam_0/image_raw
python3 -m src.camera_perception --source ros:/csi_cam_0/image_raw \
  --collect-only --spool data/spool.sqlite \
  --endpoint http://127.0.0.1:8765/frames --record-fps 10
```

`ros:/…` nghe topic `sensor_msgs/Image` qua `rospy` và `cv_bridge` trong Python 2. Nếu xe không chạy ROS camera và CSI đang rảnh, chọn `--source csi`. Nguồn CSI cần OpenCV có GStreamer và Argus. Khi ghi lượt xe di chuyển, dùng điều khiển tay đã có với nguồn camera ROS, hoặc phương thức điều khiển riêng không chiếm CSI.

Mỗi frame được lưu SQLite trên xe trước khi gửi. PC lưu theo cặp `session_id`/`frame_id` rồi mới xác nhận. Nếu rớt tunnel, mở lại tunnel để tiến trình đang ghi tự gửi tiếp. Khi đã dừng tiến trình thu, gửi bù bằng lệnh sau trên xe.

```bash
python3 -m src.camera_record send --spool data/spool.sqlite \
  --endpoint http://127.0.0.1:8765/frames
```

Xuất ảnh trên PC. Mỗi thư mục session chứa `images/` và `frames.jsonl`. `capture_ns` lấy từ header ROS nếu có và lấy từ thời điểm đọc khung hình nếu dùng CSI. Metadata còn giữ số thứ tự từ nguồn ROS để kiểm tra khoảng trống khi thu.

```powershell
python -m src.camera_record export --database eval_results/camera/received.sqlite --output eval_results/camera/sessions
```

## Gán nhãn và train trên PC

Thu ở nhiều lượt và nhiều cách đặt biển. Bao gồm đoạn thẳng, cua, giao lộ, biển xa/gần, các góc và ánh sáng khác nhau, cùng ảnh trống và mặt sau biển làm mẫu âm. Chia train/val/test theo **toàn bộ lượt ghi** và giữ một cách bố trí biển độc lập để đo sai số.

Xuất hộp giới hạn theo [định dạng YOLO Detect](https://docs.ultralytics.com/datasets/detect/). Ví dụ `data.yaml` dưới đây liệt kê bảy lớp dự kiến. Nếu cần đọc giá trị giới hạn tốc độ, gán mỗi giá trị thực tế một lớp như `speed_limit_20`. Chỉ bổ sung `road_one_way` và `road_two_way` khi ảnh có dấu hiệu đã xác minh. Dùng đúng thứ tự ID lớp trong tập nhãn.

```yaml
path: E:/datasets/smartcity-signs
train: images/train
val: images/val
test: images/test
names: [stop, speed_limit, left, right, straight, no_entry, pedestrian]
```

```powershell
python -m pip install ultralytics onnx onnxruntime
python -m src.camera_train_signs --data E:/datasets/smartcity-signs/data.yaml --device 0 --output checkpoints/smartcity_signs.onnx
```

Chọn `--device cpu` nếu PC không dùng được CUDA. Lệnh train tắt lật ảnh ngang và dọc để tránh làm sai ngữ nghĩa biển rẽ. Export dùng batch 1, đầu vào tĩnh 640×640 mặc định, ONNX opset 13 và kiểm tra IR ≤ 8. Ảnh được letterbox, giữ tỷ lệ. [Ultralytics Export](https://docs.ultralytics.com/modes/export) · [ONNX Runtime Compatibility](https://onnxruntime.ai/docs/reference/compatibility.html)

## Chạy lại và đo trên xe

Chạy trên thư mục `images/` của một session hoặc tệp video. `--preview` mở cửa sổ xem trên PC; nhấn `q` hoặc `Esc` để đóng. Có thể bỏ `--sign-model` trong lúc hiệu chỉnh vạch.

```powershell
python -m src.camera_perception --source "eval_results/camera/sessions/SESSION_ID/images" --sign-model checkpoints/smartcity_signs.onnx --log eval_results/camera/replay.jsonl --preview
```

Hiệu chỉnh `roi`, `camera_center_x`, `reference_y` và `surface_hsv` bằng ảnh của xe-3. Chọn điểm tham chiếu nằm trên mặt đường phía trước xe và để ROI đủ rộng để thấy hai mép. Ví dụ `lane.json` dưới đây minh họa cú pháp cho mặt đường xám tối trên nền sáng. Ngưỡng màu này cần được đo lại trên ảnh sa bàn mẫu.

```json
{
  "camera_center_x": 0.5,
  "reference_y": 0.86,
  "surface_hsv": [[[0, 0, 0], [179, 75, 100]]]
}
```

Nếu mặt đường đồng màu với nền hoặc mất tương phản, chế độ này có thể trả `unknown`. Thử ảnh thẳng, cua và ngã giao để đo tỷ lệ có hai mép hợp lệ. Ở nút giao phân nhánh rõ trong vùng đang xét, giữ `unknown` đến khi xác định được hành lang tiếp theo.

Sau khi chép `smartcity_signs.onnx` và `lane.json` lên xe, chạy nhận diện cùng bộ ghi nếu cần. Tên tệp log phải mới cho mỗi lượt.

```bash
python3 -m src.camera_perception --source ros:/csi_cam_0/image_raw \
  --lane-config lane.json --sign-model smartcity_signs.onnx \
  --sign-hz 5 --log perception-run1.jsonl --limit 400
```

- Xác nhận phiên bản JetPack và provider ONNX Runtime trên chính xe-3. Mặc định dùng CPU. `--provider TensorrtExecutionProvider` cần bản ONNX Runtime đã tích hợp TensorRT tương thích. Chỉ dùng bản tăng tốc sau khi chạy cùng video để đối chiếu kết quả. Jetson Nano đời đầu thuộc dòng JetPack 4. [NVIDIA JetPack Archive](https://developer.nvidia.com/embedded/jetpack-archive)
- Đo recall theo lớp và theo kích thước biển trong ảnh, báo nhầm mỗi phút, tỷ lệ `unknown` và sai chiều trên các đoạn đã gán nhãn. Với vạch, đo tỷ lệ thấy đúng cặp biên và sai số tâm khi có biên. Đọc FPS, p50/p95 xử lý và độ trễ nhận frame đến kết quả trong log. Mốc 5 Hz chỉ là cấu hình thử.
- Dùng OpenCV làm baseline khi mặt đường nổi rõ so với nền. Nếu độ tương phản thay đổi ở cua, bóng hoặc nút giao, có thể gán mask `road_surface` và `background` từ ảnh thật, rồi so với mô hình segmentation nhẹ như PP-LiteSeg-STDC1 trên cùng các lượt test. [PP-LiteSeg](https://arxiv.org/abs/2204.02681)

Kết quả hiện có trên PC gồm test hình học, dấu hiệu chiều đường, retry HTTP, export và replay. Cần ảnh Smart City thật và quyền đăng nhập `jetracer-3` để hiệu chỉnh, huấn luyện biển và đo tốc độ trên xe.
