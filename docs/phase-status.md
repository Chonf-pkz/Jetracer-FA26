# Trạng thái Speedtrack — 20/11/2026

Nhánh: `main`. Giữ nguyên các commit theo phase, không squash và không dùng nhánh codex riêng. Smartcity nằm ngoài đợt triển khai này.

| Phase | Kết quả | Commit |
|---|---|---|
| 0 | Kế hoạch, hợp đồng model/metrics, bỏ qua artifact cục bộ | `5833200` |
| 1 | Ba kiến trúc, train/config, annotations, weak supervision và export | `a1f042a` |
| 2 | Runtime Nano, offline evaluation, lưu metrics và comparison | `6cd3694` |
| 3 | Notebook chọn model, vòng đời benchmark và cell visualization | `f55679d` |
| 4 | README, protocol, lệnh tự train và bằng chứng kiểm tra | `c6d3d78` |

Mỗi commit có summary và description. Không commit dataset, checkpoint,
model export, mask đề xuất hoặc recordings.

## Đã xác minh

- 23 kiểm thử training/data/model/annotation, cùng 3 subtest export kiến trúc.
- 29 kiểm thử runtime/benchmark/offline evaluation.
- 32 kiểm thử notebook và vòng đời điều khiển.
- Tổng: **84 kiểm thử và 3 subtest qua**. Renderer comparison được kiểm tra
  lại sau khi đồng bộ màu các model giữa những panel.
- Cả ba kiến trúc thực sự được export ONNX trong kiểm thử; so sánh số học với
  PyTorch dùng tensor thử. Đây không phải kết quả accuracy trên dataset cuộc thi.
- Sáu cell notebook khớp generator, không có saved outputs. Runtime và code cell
  parse theo Python 3.6; việc này không thay cho chạy trên image JetPack thật.
- Đã xem biểu đồ 3 lượt bằng fixture tổng hợp, có nhãn thiếu và giá trị 0.
  Artifact ở `reports/verification/` chỉ dùng kiểm tra bố cục, không phải benchmark.
- Đã review và kiểm thử các tình huống inference chậm, ghi đĩa chậm, STOP,
  chuyển model/mode, lỗi từ model cũ, watchdog và chạy lại dashboard.
- Bản sửa export segmentation: 15 kiểm thử liên quan đã qua, gồm 7 regression
  mới. Xác thực xác suất và mask, giữ sai số logits thô trong manifest; xem
  [nguyên nhân và bằng chứng](export-validation.md). Đây là lượt kiểm tra riêng
  sau bộ 84 kiểm thử ban đầu.

## Dữ liệu và việc bạn tự chạy

Dataset gốc giữ nguyên tại
`E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26\dataset\track_lane_dataset\dataset_steering`.
Có 5.491 frame/6 session; 5.449 frame MANUAL chạy tiến được dùng để chia
train/validation/test thành 3.253/1.104/1.092.

Đã tạo 5.491 mask đề xuất cục bộ trong `annotations/proposals/weak_all/`:
tất cả vẫn `proposed`, không có mask `reviewed`. Chúng chỉ vào training khi dùng
config weak rõ ràng. IoU cần mask test được kiểm tra riêng.

Theo yêu cầu mới nhất, **không chạy full training hoặc benchmark dataset tiếp**.
Các lệnh tự train, export, đánh giá và copy sang Nano nằm trong README.
Checkpoint chẩn đoán bị ngắt từ lượt trước được giữ trong `.local/diagnostics/`,
không nằm ở đường dẫn model bàn giao hoặc trong Git.

Hiện đã có checkpoint do bạn train cho cả ba model. Bản sửa export dùng lại
checkpoint segmentation hiện có; không chạy training mới. Chưa công bố kết quả
accuracy/lap time của cuộc thi. Bạn cần đánh giá offline và ghi 1–3 lượt chạy
thật trên Nano để cell cuối hiển thị metrics live. Thời gian vòng/chạm vạch/can
thiệp cần người đánh dấu; không có quan sát thì giá trị là unknown.

## Các lệnh kiểm tra

```powershell
python -m pytest tests/test_training_data.py tests/test_training_models.py tests/test_training_train.py tests/test_annotations.py -q
python -m unittest tests.test_export_validation tests.test_training_models tests.test_training_evaluate -v
python -m pytest tests/test_runtime_models.py tests/test_benchmark_runs.py tests/test_training_evaluate.py -q
python -m pytest tests/test_notebook.py tests/test_notebook_safety.py -q
python generate_notebook.py
git diff --check
git log --format="%h%n%s%n%b"
```
