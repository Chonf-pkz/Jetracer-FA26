# DECIDE: LiDAR lái, camera đọc đèn

Chương trình: `tools/decide_drive.py`. LiDAR quyết định đi đâu và né gì. Đèn chỉ được làm xe chậm lại hoặc dừng, không bao giờ lái. Mất ảnh quá 0,5 giây thì xe đứng yên.

| Phần | Mã nguồn |
|---|---|
| Lái và né vật | `tools/lidar_drive.py`, `runtime/gap_follow.py`, `runtime/lidar_centering.py` |
| Lách khe hẹp kiểu chữ S | `runtime/narrow_gap.py` |
| Đọc đèn, ghép hai cảm biến | `runtime/jet5_decide.py` |
| Mô phỏng 3D | `camera_only/sim/` |

## Chạy trên xe

Tắt ROS và mọi kernel notebook trước: chương trình đọc thẳng LiDAR, motor và camera. Đóng gói trên laptop:

```powershell
python tools/build_decide.py
```

Lệnh in ra tên gói trong `.local/`. Chép lên xe, giải nén vào một thư mục mới, rồi chạy trong thư mục đó:

```bash
python3 decide_drive.py --duration 60                          # chỉ quan sát, không mở motor
python3 decide_drive.py --drive --speed 0.15 --duration 60     # kê bánh hổng trước, rồi mới đặt xuống sàn
```

- Đèn đỏ thì bánh đứng, xanh thì bánh quay. Thử 5 lần khi kê bánh rồi mới chạy đất.
- Che camera **không** làm xe dừng, vì ảnh đen vẫn là ảnh. Dừng bằng Ctrl+C.
- Xe chạm vật khi log ghi `arc_narrow` thì thêm `--no-narrow`. Xe rẽ yếu hơn mong muốn thì thêm `--old-steer`.

## Log

| File trong `logs/` | Nội dung |
|---|---|
| `decision_noros_*.jsonl` | Mỗi vòng quét: 360 khoảng cách, trạng thái đèn, giờ của ảnh đã dùng, quyết định, lệnh gửi motor |
| `camera_*.jsonl` | Mỗi ảnh: giờ, màu đèn, khoảng cách tới vạch |
| `camera_*.avi` | Ảnh gốc 5 hình mỗi giây |

Trường `inputs.camera` giống nhau ở hai file `.jsonl`, nên đối chiếu được từng quyết định với từng ảnh.

## Kết quả

**Trên xe (26/12/2026):** xe dừng ở đèn đỏ, đi tiếp khi đèn xanh và né được vật LiDAR thấy. Các lượt này dùng bản thử có thêm bộ lọc màu đèn chưa đưa vào repo. Lỗi còn lại: đâm hộp thấp dưới mặt quét LiDAR, đi vào đường cụt rồi phải lùi ra, và có lúc đọc vật màu đỏ hoặc nâu thành đèn đỏ.

**Phát lại 177 bản ghi camera thật:** giữ xe ở cả 7 lần gặp đèn đỏ, không giữ nhầm lần nào. Bộ đọc đèn được chỉnh trên chính các bản ghi này, nên kết quả trên dữ liệu mới có thể kém hơn.

**Mô phỏng khe hẹp** (đường 40 cm, xe rộng 18 cm):

| Khe | Chưa có phần lách khe | Có phần lách khe |
|---|---|---|
| 28 cm | 1/8 | 38/38 |
| 26 cm | 0/8 | 28/30 |
| 24 cm | – | 8/38, còn lại xe từ chối |
| 22 cm | – | 0/12, xe từ chối |

Bảng đo với mô hình lái cũ. Sau khi thay bằng số đo thật của xe (độ cong = 6,5 × `angular`, trễ 0,27 s), khe 28 và 26 cm qua 24/24.

## Giới hạn

- Vật thấp hơn mặt quét LiDAR: mô phỏng đâm 3/3 lượt, trên xe cũng đã đâm.
- Cua phải gấp vào nút có đèn thì đèn nằm ngoài khung ảnh: mô phỏng vượt đỏ 2/3 lượt.
- Đường phải có vách hai bên, vì LiDAR không thấy vạch in.
- Chưa đọc biển rẽ ở nút giao xung đột và chưa đỗ xe. Không có bản đồ nên xe không biết tuyến phải đi.
