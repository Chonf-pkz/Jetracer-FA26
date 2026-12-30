# Jetson AI Racer Challenge

Phần mềm cho xe NVIDIA JetRacer trong cuộc thi **Jetson AI Racer Challenge – Fall 2026** (Đại học FPT TP.HCM). Xe tự bám làn trên đường đua, đọc biển báo và đèn giao thông bằng camera, né vật cản bằng LiDAR.

| Thành viên | MSSV | Phụ trách |
|---|---|---|
| **Lê Nhật Khanh** | SE203650 | Speed Track, Smart City (See, Decide) |
| **Hồ Lê Thiên An** | SE201566 | Speed Track, Smart City (Sense, Decide) |

**Trường:** Đại học FPT (FPT University). 
**Kết quả:** top 4 Speed Track vòng loại, vào chung kết.
**Đội:** Dekisugi.

## Bài toán

| Bài | Cảm biến | Xe phải làm gì |
|---|---|---|
| **Speed Track** | Camera | Chạy nhanh trên đường đua khép kín mà không chệch khỏi làn |
| **Smart City – SEE** | Camera | Đi trong sa bàn, rẽ theo biển báo, dừng ở đèn đỏ |
| **Smart City – SENSE** | LiDAR | Đi qua khu vực có vật cản mà không va chạm |
| **Smart City – DECIDE** | Camera + LiDAR | Vừa né vật cản vừa tuân theo đèn giao thông |

Ban tổ chức đặt biển báo và vật cản trong ngày thi. Vì vậy xe chỉ quyết định từ dữ liệu cảm biến của chính lượt chạy: **không có bản đồ sa bàn, không có tuyến đường lập sẵn**.

## Tính năng chính

**Speed Track**
- So sánh ba hướng bám làn trên cùng tập dữ liệu: PilotNet, MobileNetV3-Small, và phân vùng làn kết hợp hình học.
- Bộ điều khiển ga tự giảm tốc khi vào cua hoặc khi dự đoán dao động.
- Tùy chọn điều chỉnh ga bằng Q-learning, mặc định tắt.
- Dashboard trong notebook: thu dữ liệu, đổi model, chạy tự động, đo benchmark và so sánh các lượt.

**SEE** ([chi tiết](docs/see.md))
- Đọc biển rẽ trái, rẽ phải, đi thẳng và cấm vào; chỉ nhận lệnh khi nhiều ảnh cho cùng kết quả.
- Trải ảnh xuống mặt sàn để tính điểm vào cua bằng mét, tự lùi khi không đủ chỗ.
- Khóa ga khi gặp đèn đỏ, tách riêng khỏi phần lái.

**SENSE** ([chi tiết](docs/sense.md))
- Chọn khe đi được từ mỗi vòng quét LiDAR, giữ xe giữa hai vách.
- Giới hạn tốc độ theo quãng trống phía trước.
- Tự tìm đường lùi ra khi bị chặn.
- Chạy qua ROS 1 hoặc đọc thẳng LiDAR và motor không cần ROS.

**DECIDE** ([chi tiết](docs/decide.md))
- LiDAR lái, camera đọc đèn. Đèn chỉ có quyền giảm tốc hoặc dừng.
- Lách khe hẹp bằng đường cong chữ S, kiểm tra lại ở mỗi vòng quét.
- Ghi log từng quyết định kèm đúng dữ liệu cảm biến đã dùng.

## Công nghệ

| Nhóm | Sử dụng |
|---|---|
| Phần cứng | Jetson Nano, Waveshare JetRacer ROS AI Kit, camera CSI IMX219, RPLIDAR A1 |
| Học sâu | PyTorch 2.6, torchvision, ONNX, ONNX Runtime, TensorRT, YOLOv8n |
| Thị giác máy tính | OpenCV, phép chiếu mặt sàn (BEV), hiệu chỉnh méo ống kính, optical flow |
| Robot | ROS 1 Melodic, rosbag, follow-the-gap, mô hình xe đạp |
| Mô phỏng | Mô phỏng camera và LiDAR 3D tự viết bằng NumPy và OpenCV |
| Công cụ | Python (3.12 trên PC, 3.6 và 2.7 trên xe), Jupyter, Docker, pytest |

## Cách chạy

Các lệnh PowerShell chạy trên PC từ thư mục gốc của repo. Các lệnh `bash` chạy trên xe. Dữ liệu và trọng số model **không nằm trong repo**, nên phần cần model phải tự huấn luyện trước.

### Thử nhanh trên PC, không cần xe

```powershell
python -m pip install -r camera_only/sim/requirements.txt
python -m camera_only.sim.decide --seconds 35
```

Lệnh này chạy bộ lái DECIDE thật trong mô phỏng 3D và in kết quả từng kịch bản.

### Speed Track: huấn luyện và xuất model

```powershell
python -m pip install -r requirements-cuda124.txt
python -m pip install -r requirements-train.txt
$datasetDir = 'dataset/track_lane_dataset/dataset_steering'
python -m training.train --config configs/mobilenet_v3_small.json --dataset-dir $datasetDir --split-file configs/speedtrack-split.json --output-dir checkpoints/mobilenet_v3_small --device cuda
python -m training.export --checkpoint checkpoints/mobilenet_v3_small/best.pt --output-dir models/mobilenet_v3_small
python -m training.evaluate --model-dir models/mobilenet_v3_small --dataset-dir $datasetDir --split-file models/mobilenet_v3_small/split.json --output-dir reports/mobilenet_v3_small
```

- Model khác: đổi config sang `configs/pilotnet.json` hoặc `configs/lane_segmentation_weak.json`. Hướng phân vùng cần [tạo mask trước](docs/annotation-workflow.md).
- Dữ liệu khác: tạo cách chia mới bằng `python -m training.data --dataset-dir $datasetDir --output split-moi.json`, rồi dùng file đó cho mọi model.
- Không có GPU: bỏ dòng cài đầu tiên và dùng `--device cpu`.

### Speed Track và SEE: chạy trên xe

```powershell
ssh jetson@DIA_CHI_XE "mkdir -p ~/Dekisugi/camera_only/training"
scp -r runtime models live_inference.ipynb live_inference_v12.ipynb jetson@DIA_CHI_XE:Dekisugi/
scp -r camera_only/training/src jetson@DIA_CHI_XE:Dekisugi/camera_only/training/
```

Trên xe, mở `live_inference.ipynb` cho Speed Track hoặc `live_inference_v12.ipynb` cho SEE. Chạy các ô từ trên xuống, nạp model, đặt giới hạn ga rồi chọn AUTO. Môi trường trên xe dựng sẵn bằng [Docker](docker/jetson/README.md).

### SENSE: né vật cản bằng LiDAR

```powershell
python tools/deploy_lidar.py jetson@DIA_CHI_XE
```

Trên xe, trong `~/Dekisugi/lidar-thi`, để `bash thi.sh ros` chạy ở một cửa sổ riêng rồi lần lượt:

```bash
bash thi.sh                        # chỉ quan sát, xe đứng yên
bash thi.sh --bench                # kê bánh hổng, thử lái và motor
bash thi.sh --drive --speed 0.3    # chạy thật, dừng bằng Ctrl+C
```

### DECIDE: kết hợp LiDAR và camera

```powershell
python tools/build_decide.py
```

Chép gói vừa tạo trong `.local/` lên xe, giải nén, tắt ROS và notebook, rồi:

```bash
python3 decide_drive.py --duration 60                         # chỉ quan sát
python3 decide_drive.py --drive --speed 0.15 --duration 60    # chạy thật
```

**An toàn:** luôn kê bánh hổng ở lần chạy đầu, có người đứng cạnh xe, và không bật hai chương trình điều khiển motor cùng lúc.

## Kết quả

| Nội dung | Kết quả | Cách đo |
|---|---|---|
| Né vật bằng LiDAR | 4 lượt trên sa bàn, lệnh tốc độ tới 0,79 m/s | Trên xe |
| Dừng đèn đỏ kết hợp né vật | Dừng khi đỏ, đi khi xanh, né vật LiDAR thấy; vẫn có lúc nhận nhầm đỏ và đâm hộp thấp | Trên xe, bản thử có thêm bộ lọc màu đèn |
| Quãng đi thêm sau lệnh dừng | Tối đa 0,026 m ở 0,15 m/s và 0,132 m ở 0,80 m/s | Trên xe, 32 lượt phanh ¹ |
| Log khớp dữ liệu LiDAR | 473/475 quyết định khớp vòng quét, 2 còn lại là lệnh dừng do mất quét | Bản ghi từ xe ¹ |
| Số lần chọn né trên 479 vòng quét | 207, so với 17 của cách chia ba vùng | Phát lại bản ghi ¹ |
| Đọc đèn đỏ | Giữ xe ở 7/7 lần, không giữ nhầm | Phát lại 177 bản ghi, cũng là dữ liệu dùng để chỉnh |
| Phân vùng làn (R5) | IoU 0,944 | 32 ảnh validation |
| Nhận diện biển (R5) | 28/29 biển, 3 phát hiện sai | 54 ảnh validation |
| Lách khe 28 cm và 26 cm | 38/38 và 28/30 lượt | Mô phỏng, chưa chạy trên xe |

¹ Đo bằng phiên bản trước của bộ lái LiDAR (commit `e272b0e`).

**Giới hạn đã biết**
- LiDAR không thấy vật thấp hơn mặt quét.
- Nhận diện đèn có thể nhầm vật màu đỏ trong nền.
- `live_inference_v13_2.ipynb`, tùy chọn `--steer-fix` và phần lách khe hẹp chưa được kiểm chứng trên xe.
- R5 dừng trước khi vào cua ở cả hai lượt chạy motor đã ghi.

## Cấu trúc mã nguồn

```text
├── live_inference.ipynb         Speed Track: dashboard trên xe
├── live_inference_v12.ipynb     SEE: bản đã chạy trên xe
├── live_inference_v13_2.ipynb   SEE: bản mới nhất, chưa chạy trên xe
├── generate_notebook.py         Nguồn sinh ra live_inference.ipynb
├── training/                    Speed Track: dữ liệu, model, huấn luyện, xuất ONNX, đánh giá
├── runtime/                     Mã chạy trên xe
│   ├── predictor.py, controller.py, geometry.py    Bám làn và điều khiển ga
│   ├── jet5_*.py                                   Biển báo, đèn, tính cua (SEE)
│   ├── gap_follow.py, lidar_centering.py           Né vật và giữ giữa đường (SENSE)
│   └── jet5_decide.py, narrow_gap.py               Ghép hai cảm biến (DECIDE)
├── tools/                       Chương trình chạy xe, đóng gói, ghi và kiểm tra log
│   ├── lidar_drive.py, lidar_drive_ros.py          SENSE
│   └── decide_drive.py                             DECIDE
├── camera_only/
│   ├── jetson/                  R5: camera qua ROS và TensorRT
│   ├── training/                Huấn luyện model làn và biển báo cho R5
│   └── sim/                     Mô phỏng 3D
├── configs/                     Tham số model, xe và cảm biến
├── docker/jetson/               Môi trường chạy cho Jetson Nano
├── docs/                        Tài liệu từng phần
└── tests/                       Kiểm thử tự động
```

## Kiểm thử

```powershell
python -m pip install -r requirements-dev.txt -r requirements-smartcity-laptop.txt -r camera_only/sim/requirements.txt
python -m pytest tests --ignore=tests/test_lidar_drive_ros.py
python -m pytest tests/test_lidar_drive_ros.py
python -m pytest camera_only/sim/test_decide.py
```

Kiểm thử dùng phần cứng giả và dữ liệu mẫu, không thay cho việc chạy thử trên xe. Phần R5 có [bộ kiểm thử riêng](camera_only/README.md).

## Tài liệu

- Từng phần: [SEE](docs/see.md), [SENSE](docs/sense.md), [DECIDE](docs/decide.md), [camera R5](camera_only/jetson/README_R5.md), [mô phỏng](camera_only/sim/README.md)
- Speed Track: [quy ước model](docs/model-contract.md), [gán nhãn làn](docs/annotation-workflow.md), [kiểm tra bản xuất](docs/export-validation.md), [quy trình benchmark](docs/benchmark-protocol.md)
- [Bản thảo bài báo kỹ thuật](docs/technical-paper.tex)
