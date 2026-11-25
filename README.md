# Jetracer-FA26 — Speedtrack benchmarks

Ba hướng dùng chung session split, preprocessing có manifest, controller ga và
giao thức đo trên xe. Smartcity là phase tiếp theo.

| Model | Học từ | Input RGB sau crop | Config |
|---|---|---|---|
| PilotNet | Góc lái tay cầm, khởi tạo mới | 200×66 | `configs/pilotnet.json` |
| MobileNetV3-Small | ImageNet + góc lái tay cầm | 256×96 | `configs/mobilenet_v3_small.json` |
| Lane segmentation + geometry | ImageNet + mask biên đường | 256×96 | `configs/lane_segmentation_weak.json` |

Config segmentation weak dùng mask HSV tự sinh, **không coi là nhãn đã duyệt**.
Checkpoint/manifest lưu nguồn nhãn và giới hạn này. `configs/lane_segmentation.json`
là lựa chọn chỉ dùng mask được kiểm tra thủ công. IoU chỉ được tính trên mask
đã duyệt; góc lái vẫn có thể đánh giá bằng nhãn tay cầm trên session test.

## Các phase và commit

1. **Phase 0:** kế hoạch, hợp đồng model/metrics, bỏ qua artifact cục bộ khi commit.
2. **Phase 1:** dataset, ba kiến trúc, config, train, mask và export ONNX.
3. **Phase 2:** runtime Nano, đánh giá offline, ghi metrics và biểu đồ so sánh.
4. **Phase 3:** notebook chọn model, ghi từng lượt và cell visualization cuối.
5. **Phase 4:** lệnh sử dụng, protocol benchmark, kiểm thử và bàn giao.

Mỗi phase có commit với summary và description riêng. Dataset, checkpoint,
model export, mask đề xuất và lượt chạy nằm trong `.gitignore`.
Xem [trạng thái](docs/phase-status.md) và [kế hoạch](docs/plans/2026-11-20-speedtrack-benchmarks.md).

## Train trên PC

Các lệnh dưới đây để bạn tự chạy; không tự động train khi mở notebook.
Môi trường đã kiểm tra: Python 3.12, PyTorch 2.6.0, torchvision 0.21.0.
Với GPU NVIDIA trên PC, cài đúng CUDA wheel trước rồi cài các thư viện còn lại.
Nếu dùng Conda, activate môi trường train trước khi chạy các lệnh này. Lệnh
`pip install -r requirements-train.txt` riêng lẻ không chuyển bản PyTorch CPU
đã có sang CUDA.

```powershell
python -m pip install -r requirements-cuda124.txt
python -m pip install -r requirements-train.txt
python -c "import sys, torch; print(sys.executable); print(torch.__version__, torch.version.cuda, torch.cuda.is_available()); assert torch.cuda.is_available(), 'Python hiện tại chưa dùng được CUDA'"
$datasetDir = 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26\dataset\track_lane_dataset\dataset_steering'
$splitFile = 'configs/speedtrack-split.json'
```

`requirements-cuda124.txt` chọn rõ `torch==2.6.0+cu124` và
`torchvision==0.21.0+cu124` theo [cặp phiên bản chính thức của PyTorch](https://pytorch.org/get-started/previous-versions/#v260).
Cài file này riêng để CUDA index không áp dụng sang các thư viện khác. Máy chỉ
dùng CPU có thể bỏ qua file CUDA và chạy với `--device cpu`.

Nếu gặp `CUDA requested but unavailable`, kiểm tra kết quả lệnh trên trong chính
terminal đang train. `2.6.0+cpu` và `torch.version.cuda = None` nghĩa là interpreter
đó đang dùng CPU wheel. `sys.executable` giúp phát hiện việc VS Code/Conda dùng
Python khác với Python đã cài CUDA. Chọn đúng interpreter hoặc cài file CUDA
trong đúng môi trường, kiểm tra lại rồi chạy lệnh train cũ; không cần đổi model.

Chạy từ thư mục project chứa `training/`. Split đã có cho 6 session ngày 19/11/2026:
3.253 frame train, 1.104 validation và 1.092 test sau khi chỉ giữ MANUAL chạy tiến.
Giữ cùng một split cho mọi model. Với dataset khác, tạo một split mới rồi dùng
cùng file đó cho cả ba hướng:

```powershell
python -m training.data --dataset-dir $datasetDir --output configs/speedtrack-split.json
```

Tạo mask weak một lần nếu chưa có `annotations/proposals/weak_all/manifest.csv`:

```powershell
python -m training.annotations propose --dataset-dir $datasetDir --output-dir annotations/proposals/weak_all --stride 1
```

Lệnh này giữ nguyên ảnh gốc, tạo PNG mask, CSV trạng thái `proposed` và
`gallery.html`. Nó từ chối ghi đè thư mục có sẵn. Chi tiết kiểm tra/sửa mask ở
[annotation workflow](docs/annotation-workflow.md).

Chọn chạy một, hai hoặc cả ba lệnh:

```powershell
python -m training.train --config configs/pilotnet.json --dataset-dir $datasetDir --split-file $splitFile --output-dir checkpoints/pilotnet --device cuda
python -m training.train --config configs/mobilenet_v3_small.json --dataset-dir $datasetDir --split-file $splitFile --output-dir checkpoints/mobilenet_v3_small --device cuda
python -m training.train --config configs/lane_segmentation_weak.json --dataset-dir $datasetDir --split-file $splitFile --output-dir checkpoints/lane_segmentation --device cuda
```

Thay `--device cuda` bằng `--device cpu` nếu không dùng GPU. Các config giới hạn
30 epoch, early stopping sau 7 epoch validation không cải thiện, cache ảnh uint8
tối đa 512 MiB và cân bằng mẫu có giới hạn. MobileNet warmup backbone 3 epoch;
sau đó backbone LR `1e-5`, head/decoder LR `1e-4`. CLI ghi đè được config, ví dụ
`--epochs 10 --batch-size 16 --no-cache-images`.

Mỗi thư mục checkpoint có `best.pt`, `last.pt`, `split.json`, `history.json` và
`training.json`. `best.pt` được chọn theo validation, không theo test. Khi thử
hyperparameter, đọc validation; chỉ dùng test để đánh giá cấu hình đã chốt.

## Export và đánh giá offline

Sau khi train, đổi danh sách `$modelIds` theo các model đã hoàn thành:

```powershell
$modelIds = @('pilotnet', 'mobilenet_v3_small', 'lane_segmentation')
foreach ($modelId in $modelIds) {
    python -m training.export --checkpoint "checkpoints/$modelId/best.pt" --output-dir "models/$modelId"
    if ($LASTEXITCODE -ne 0) { throw "Export thất bại: $modelId" }
    python -m training.evaluate --model-dir "models/$modelId" --dataset-dir $datasetDir --split-file "models/$modelId/split.json" --output-dir "reports/$modelId"
    if ($LASTEXITCODE -ne 0) { throw "Evaluation thất bại: $modelId" }
}
```

Export kiểm tra PyTorch/ONNX Runtime trên ba tensor, lưu IR/opset thực tế và
SHA256. Đầu ra mỗi model là `model.onnx`, `manifest.json`, `split.json`.
Steering được so sánh trực tiếp; segmentation so sánh xác suất sau sigmoid với
`rtol=2e-4`, `atol=2e-5` và yêu cầu mask tại ngưỡng `0.5` trùng từng pixel.
Sai số logits thô vẫn được lưu riêng trong manifest. Nếu từng gặp lỗi export
segmentation trên tensor phẳng, cập nhật bản sửa rồi chạy lại lệnh export model
đó; dùng lại `best.pt`, không cần train lại. Xem [cách xác thực export](docs/export-validation.md).
`reports/<model>/report.json` và `predictions.csv` chứa MAE/RMSE, zero-steering
baseline, prediction coverage, lỗi geometry và provenance. MAE segmentation
chỉ trên frame geometry dự đoán được: phải đọc **coverage/failures** cùng MAE.

Nếu đã có mask test được duyệt, thêm `--annotations path/to/manifest.csv` khi
đánh giá segmentation để tính IoU. Không có mask duyệt thì IoU là unknown.
Muốn đánh giá validation thay test, thêm `--partition validation`.

## Đưa lên Jetson Nano

Nano cần môi trường camera/driver `jetcam`, `jetracer` (hoặc driver dự phòng),
OpenCV hỗ trợ GStreamer, NumPy, traitlets và ipywidgets. Dùng ONNX Runtime phù
hợp Python/JetPack đang có; không cài requirements train lên Nano.
`requirements-runtime.txt` chỉ liệt kê thư viện UI/metrics; camera, OpenCV và
ONNX Runtime cần bản tương thích image JetPack. Runtime không import PyTorch.

```powershell
ssh jetson@<JETSON_IP> "mkdir -p /home/jetson/Dekisugi"
scp live_inference.ipynb jetson@<JETSON_IP>:/home/jetson/Dekisugi/
scp -r runtime models jetson@<JETSON_IP>:/home/jetson/Dekisugi/
```

Mở notebook từ `/home/jetson/Dekisugi`. Giữ `COLLECTION_ONLY = True` để chỉ thu
dataset mà không cần model/runtime. Khi thử model, đặt `False`, restart kernel,
chạy các cell setup rồi dashboard. Trong tab **Auto**, chọn model và bấm
**Nạp model (STOP)**. Nạp model luôn dừng xe và đưa Auto max throttle về 0.
Tab **Record** vẫn chỉ ghi dataset ảnh raw ở MANUAL; AUTO dùng video/log validation.

## Benchmark và visualization trong notebook

1. Nạp model, đặt giới hạn ga, chọn AUTO. Ghi cùng track và điều kiện so sánh.
2. Tab **Benchmark**: chỉ bật xác nhận quan sát khi có người ghi đầy đủ sự kiện.
3. Bấm **Bắt đầu lượt chạy** tại vạch xuất phát. Cấu hình được khóa trong lượt.
4. Mỗi lần hoàn tất vòng bấm **Qua vạch / hết vòng**; ghi **Chạm vạch** khi có.
   **Can thiệp + STOP** ghi sự kiện và dừng xe.
5. **Kết thúc lượt chạy** dừng xe, lưu kết quả. Chuyển mode/model hoặc lỗi cũng
   kết thúc lượt với reason riêng. Lặp lại với model tiếp theo.
6. Chạy **cell cuối**, chọn 1–3 lượt đã kết thúc rồi bấm **Compare selected runs**.
   Cell này có thể chạy sau Restart Kernel mà không khởi tạo camera/xe.

Live metrics cập nhật khoảng 1 Hz trên tối đa 1.024 frame gần nhất. Summary cuối
tính toàn lượt; biểu đồ/tables có FPS, latency p50/p95, steering jitter,
safety-stop, vòng, chạm vạch và can thiệp. Thiếu người quan sát thì các chỉ số
sự kiện là unknown, không phải 0. Đây là latency callback→command của phần mềm,
không đo trọn sensor→actuator; throttle là lệnh motor, không phải tốc độ đo được.

Mỗi lượt lưu `run.json`, `frames.csv`, `events.csv`, `summary.json` trong
`records/benchmarks/<run_id>/`. Manifest, model hash, provider và cấu hình được
chụp lại. Khác cấu hình hoặc thay contract/weights dưới cùng model ID sẽ hiện
cảnh báo so sánh. Xem [benchmark protocol](docs/benchmark-protocol.md).

## Đo lại góc lái và thu dataset sạch

**Đo góc (tab "Góc lái")**: để xe đứng yên ở STOP, chọn lệnh −1, −0.5, 0, +0.5, +1,
bấm *Đặt lái*, đo góc bánh trước thật rồi nhập và *Ghi điểm*; cuối cùng *Tính + lưu*
ra `calibration/steering.json` (góc hết cỡ, lệch tâm, RMSE). Cột
`steering_angle_est_deg` của lần record sau dùng giá trị này. Đổi sai số model sang độ:

```powershell
python -m training.evaluate --model-dir <model> --dataset-dir <dataset> --split-file <split.json> --output-dir <out> --steering-max-deg 26.4
```

Báo cáo có thêm `steering_degrees` (MAE/RMSE/bias/p95 theo độ). Lệch tâm khác 0 nghĩa
là lệnh 0 chưa đưa bánh về thẳng; chỉnh trim cơ khí trước khi thu dataset mới.

**Thu dataset sạch (tab Record)**: một người lái bằng tay cầm, một người ngồi cạnh
bấm **Chạm vạch** (nút Y) ngay khi bánh chạm/đè vạch, **Hết vòng** (nút X) khi qua
vạch xuất phát, **Frame xấu** khi frame hỏng. Mỗi phiên có thêm `flags.csv` và cột
`flag`, `lap_index` trong `labels.csv`. `training.data.load_samples` tự loại frame từ
2 giây trước đến 1 giây sau mỗi flag (`flag_before`, `flag_after`); đặt
`clean_laps_only=True` để loại cả vòng có flag. Phiên cũ không có flag chạy như trước.
`python -m training.data` in thêm số flag và vòng sạch/bẩn mỗi phiên. Lưu ý:
`flags.csv` không nằm trong hash provenance, nên đừng sửa tay giữa lúc train và evaluate.

## Kiểm thử và chỉnh notebook

```powershell
python -m pip install -r requirements-dev.txt
python -m pytest tests -q
python generate_notebook.py
git diff --check
```

`generate_notebook.py` là nguồn của notebook. Các kiểm thử dùng phần cứng giả
và file tạm, kiểm tra cả export thật qua ONNX Runtime; không thay cho kiểm tra
thực tế trên Nano/đường thi. Chưa có kết quả accuracy hoặc lap time của các
checkpoint hoàn chỉnh được công bố trong repo này.

