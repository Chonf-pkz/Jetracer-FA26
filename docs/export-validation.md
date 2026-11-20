# Xác thực export segmentation

## Lỗi tái hiện ngày 20/11/2026

Checkpoint segmentation đã train gặp lỗi so sánh logits trên tensor toàn số 0:
20.304/24.576 phần tử vượt `rtol=2e-4`, `atol=2e-5`, sai số lớn nhất
`0.05862045`. Môi trường: PyTorch `2.6.0+cu124`, ONNX/ONNX Runtime `1.23.2`,
NumPy `2.2.6`, CPUExecutionProvider, bốn CPU thread.

Gộp Conv/BatchNorm trực tiếp trong PyTorch cũng tái hiện sai lệch, trước bước
ONNX. Đổi thứ tự phép tính FP32 gây sai số, được backbone đã train khuếch đại
trên đầu vào phẳng. Các tham số kiểm tra đều hữu hạn. Tắt constant folding hoặc
graph optimization không giải quyết được: sai số logits trên tensor 0 vẫn nằm
trong khoảng `0.03223–0.07848` ở các tổ hợp đã thử.

## Miền so sánh và điều kiện đạt

Runtime tạo xác suất từ logits bằng `1 / (1 + exp(-clip(logits, -80, 80)))`,
sau đó lấy `probability >= threshold` để tạo mask đưa vào geometry controller.
Export áp dụng cùng công thức, giữ nguyên `rtol=2e-4`, `atol=2e-5` trên xác suất
và yêu cầu **không có pixel nào khác mask** tại threshold của manifest (`0.5`).
Mask trùng từng pixel dẫn đến cùng kết quả geometry với cùng cấu hình.

Cả logits PyTorch và ONNX phải đúng shape `[1,1,96,256]` và hữu hạn trước sigmoid.
Sai khác xác suất đáng kể bị từ chối kể cả khi mask giống nhau; đổi mask gần
ngưỡng cũng bị từ chối kể cả khi xác suất vẫn nằm trong tolerance. Hai model
steering tiếp tục so sánh trực tiếp đầu ra chuẩn hóa với tolerance cũ.

Manifest lưu miền xác thực, tolerances, kết quả từng probe, sai số logits thô,
sai số xác suất và số pixel khác mask. `max_absolute_error` vẫn là sai số đầu ra
thô, vì vậy giá trị này có thể lớn dù kiểm tra xác suất đạt. Không tuyên bố
logits đạt tolerance cũ.

## Bằng chứng với checkpoint đã train

Checkpoint `checkpoints/lane_segmentation/best.pt`, epoch được chọn `30`, SHA256:
`1973d1ab5e856d0ccab5f5350ecd752696279e55bc95f7c1da43ad9550312111`.

| Probe | Sai số logits lớn nhất | Sai số xác suất lớn nhất | Pixel khác mask |
|---|---:|---:|---:|
| Gaussian seed 42 | 0.00000429 | 0.000000954 | 0 |
| Toàn 0 | 0.05862045 | 0.000000114 | 0 |
| Toàn 1 | 0.00040531 | 0.00000712 | 0 |

Kiểm tra bổ sung một lần với 32 ảnh: sắp xếp đường dẫn ảnh từ các session
train/validation trong `configs/speedtrack-split.json`, chọn chỉ số bằng
`np.linspace(0, N-1, 32, dtype=int)`, áp dụng preprocessing của runtime.
Không đọc label test. Sai số xác suất lớn nhất `0.00001034`; cả 32 mask trùng
từng pixel và góc lái geometry trùng. Ảnh phẳng BGR mức 0/127/255 cũng đạt
kiểm tra xác suất và mask. Chi tiết chẩn đoán cục bộ được giữ tại
`.local/diagnostics/export-numerics/probability-audit.json`.

Exporter thông thường chỉ chạy ba tensor tổng hợp Gaussian/0/1. Audit 32 ảnh
trên không tự chạy ở mỗi lần export. Các số trên là kiểm tra tương đương hai
engine, không phải accuracy, IoU hay benchmark tốc độ. Mask weak supervision
vẫn là đề xuất chưa được duyệt. Cần đánh giá và ghi lượt chạy trên Nano để
kiểm tra chất lượng model và execution provider thực tế; không cần train lại
để sửa lỗi export này.
