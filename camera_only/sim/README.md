# Mô phỏng 3D cho DECIDE

Mô phỏng chạy trên PC, không cần cửa sổ đồ họa. Bộ lái LiDAR và bộ đọc đèn là **mã thật chạy trên xe**; mặt sàn, vách, ống kính và động học xe là mô hình.

```powershell
python -m pip install -r camera_only/sim/requirements.txt
python -m camera_only.sim.decide --seconds 35
python -m camera_only.sim.decide --scenario red_light_box --seconds 24 --video camera_only/sim/runs/thu.mp4
```

| File | Nội dung |
|---|---|
| `decide.py` | Kịch bản, vòng mô phỏng và cách chấm |
| `layout.py` | Đọc bản in sa bàn từ `assets/sa-ban-7x3m.svg` (7 × 3 m) |
| `scene.py`, `render.py` | Hình học 3D và camera phối cảnh có méo ống kính |
| `lidar.py` | LiDAR phẳng: vật thấp hơn mặt quét thì không thấy |
| `config.json` | Giá trị gốc |
| `config_jet5.json` | Giá trị đo trên xe thật, ghi rõ số nào còn giả định |

Bản đồ SVG chỉ dùng để dựng cảnh và chấm điểm. Bộ lái chỉ nhận 360 khoảng cách LiDAR và ảnh camera, không nhận vị trí xe hay tuyến đường.

Kết quả và giới hạn: [docs/decide.md](../../docs/decide.md).
