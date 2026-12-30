# Bài 3 trên mô phỏng 3D: LiDAR lái, camera đọc đèn

Viết ngày 25/12/2026. **Tất cả kết quả ở đây là mô phỏng, chưa chạy trên xe.** Số ghi "đo trên xe" lấy từ log, ảnh và nhật ký có sẵn trong repo.

## Vì sao mô phỏng cũ lệch với thực tế

| Hạng mục | Mô phỏng cũ | Thực tế | Nguồn số thực tế | Đã sửa |
|---|---|---|---|---|
| LiDAR | Không có | 7,4–8 Hz, khoảng 1/4 số góc trống | log xe | Có |
| Vách, khối trên đảo | Không có, sa bàn chỉ là mặt in phẳng | Đường giữa hai vách rộng 0,58 m | thước, `vehicle_geometry.json` | Có, vị trí và chiều cao vách còn giả định |
| Độ cao camera | 0,17 m | 0,102 m | `jet5_v12.json`; tính lại từ một ảnh khác ra 0,104 m | Có |
| Ống kính | Không méo, chúi 6° | k1 = −0,249, tâm ảnh ở hàng 234, chúi khoảng 9,7° | ảnh xe 5 | Có |
| Viền ảnh khi bật độ méo | Bị kéo nhòe (lỗi trong `render.py`) | – | xem ảnh | Có |
| Vạch qua đường | Dài 30 cm (bản vẽ cũ) | Khoảng 9–10 cm | ảnh xe 5, khớp bản vẽ `sa-ban-7x3m.svg` | Có |
| Khung đèn | Cao 0,39 m, đèn 0,29 m | Khoảng 0,31 m và 0,25 m | một ảnh, sai số cỡ 2 cm | Có |
| Màu mặt đường (0–255) | Khoảng 35 | Khoảng 95 | hai video xe 5 | Có |
| Tốc độ ở các lượt camera | Khoảng 0,27 m/s | 0,09–0,10 m/s | cột tốc độ trong log V12 | Chỉ sửa cho bài 3 |
| Khoảng cách hai trục | 0,18 m | 0,155 m | thước | Có |

Hai lý do nữa nằm ở cách chấm, không nằm ở hình:

- Các lượt "hoàn thành" trong mô phỏng cũ phần lớn do bộ lái tham chiếu, là bộ **được đọc vị trí thật và tuyến đường**. Kết quả đó không nói gì về camera. Khi chỉ dùng ảnh, bản học tăng cường mới nhất hoàn thành 0/30 lượt ngay trong mô phỏng ([RESULTS.md](../camera_only/sim/RESULTS.md)).
- So với 12 điểm mặt đường trên một ảnh thật, camera cũ lệch trung bình 16 px, camera mới 10 px. **Vẫn còn lệch**: chân trời trong ảnh thay đổi giữa các lượt.

Ảnh so sánh cũ, mới, thật: `camera_only/sim/runs/bai3/so-sanh-camera.jpg` (không đưa vào git). Video ba lượt chạy nằm cùng thư mục.

Mô phỏng cũ giữ nguyên `config.json` để các checkpoint cũ còn dùng được. Bản khớp xe là [config_jet5.json](../camera_only/sim/config_jet5.json).

## Né vật cản: code hiện tại làm được gì

Chạy `tools/lidar_drive.py` (bản lúc 22:31 ngày 25/12) cùng phần lách khe, với tốc độ tối đa 0,3 m/s, ba lượt mỗi cảnh.

| Cảnh | Kết quả |
|---|---|
| Đường trống, một vật, ba vật so le trên đường 60 cm | 9/9 qua, không chạm |
| Đường bị chắn kín | 3/3 tự lùi, quay ra và đi tiếp, không chạm |
| Vật 10 cm sát vách trên đường 40 cm (khe 28 cm) | 3/3 lách qua, không chạm, không phải lùi |
| Đèn đỏ | 3/3 dừng trước vạch khoảng 24 cm, chờ, rồi đi khi xanh |
| Đèn đỏ rồi tới vật cản (khe 28 cm) | 3/3 chờ đèn đúng rồi lách qua, không chạm |
| **Vật thấp 8 cm** | **0/3, đâm cả ba lượt** vì thấp hơn mặt quét LiDAR |
| **Không có vách** | **0/3, ra khỏi đường** vì LiDAR không thấy vạch in |
| **Cua phải từ đường ngoài vào nút đang đỏ** | **1/3, vượt đỏ hai lượt** vì đèn nằm ngoài khung ảnh |

- Khe hẹp: bộ lái LiDAR chỉ biết đi thẳng rồi cua một lần, nên từ chối khe 28 cm. [narrow_gap.py](../runtime/narrow_gap.py) thêm kiểu lách chữ S, chỉ dùng cho Bài 3. Số đo ở [bai3-chay-xe.md](bai3-chay-xe.md#kết-quả-thử).
- Thời điểm đèn đo với bộ đọc đèn trước khi sửa, chưa đo lại. Đèn chuyển đỏ trong khoảng 0,1 s trước khi mũi xe tới vạch thì xe lấn vạch, vì cần khoảng 0,3 s để dừng. Báo cáo ghi loại này là `late_red`. Quét 14 thời điểm đèn ở 0,3 và 0,5 m/s, không có kiểu vượt đỏ nào khác.

## Phải kiểm trên sa bàn thật

1. Vách hai bên đường: người dùng xác nhận có. Cần xem vách có đủ kín để LiDAR không thấy khe lớn không.
2. Chiều cao mặt quét LiDAR (đang giả định 13 cm).
3. Chiều cao vách (đang giả định 18 cm). Vách cao từ khoảng 20 cm có thể che đèn khỏi camera.
4. Vật cản thấp nhất BTC dùng cao bao nhiêu.

Sửa các số này trong `lidar` và `walls` của `config_jet5.json` rồi chạy lại.

**Chưa làm:** đọc biển rẽ ở nút giao xung đột và đỗ xe, mỗi phần 15 điểm theo thể lệ. Camera chỉ đọc đèn thì chưa có điểm hai phần này.

## Chạy mô phỏng

```powershell
$env:PYTHONPATH = "$PWD\.local\camera-sim-deps"
```

```powershell
py -m camera_only.sim.decide --seconds 35
```

```powershell
py -m camera_only.sim.decide --scenario red_light_box --seconds 24 --video camera_only\sim\runs\bai3\thu.mp4
```

Cảnh và vị trí vật cản nằm ở `SCENARIOS` trong [decide.py](../camera_only/sim/decide.py). Phần ghép LiDAR với đèn là [jet5_decide.py](../runtime/jet5_decide.py): đèn chỉ được bớt tốc độ, không bao giờ lái; mất ảnh quá 0,5 s thì xe đứng yên. Chương trình cho xe thật: [bai3-chay-xe.md](bai3-chay-xe.md).

## Sửa mô hình xe theo log sa bàn thi (26/12)

Mô phỏng này từng cho xe rẽ đúng độ cong được lệnh ở mọi tốc độ. Log thật cho thấy độ cong = 6,5 × `angular` bất kể tốc độ, và từ lúc quét tới lúc bánh đổi hướng mất 0,27 s chứ không phải khoảng 0,1 s. Đã đưa cả hai vào [config_jet5.json](../camera_only/sim/config_jet5.json) và sửa lệnh lái của Bài 3 theo. Với mô hình mới: khe 28 và 26 cm ở 0,3 và 0,5 m/s qua 24/24; đường trống, có vật, đường bị chắn, đèn đỏ, đèn đỏ rồi tới khe đều không va và không vượt đỏ. Các bảng ở trên đo với mô hình cũ.
