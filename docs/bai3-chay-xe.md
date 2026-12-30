# Bài 3 trên xe: LiDAR lái, camera đọc đèn

Chương trình: `tools/decide_drive.py`. **Chưa chạy trên xe.** Đã thử phần đọc đèn trên bản ghi thật của xe 5, phần còn lại trên mô phỏng.

LiDAR quyết định đi đâu và né gì. Đèn chỉ được làm xe chậm lại hoặc dừng. Mất ảnh quá 0,5 giây thì xe đứng yên.

## Cần có

- Xe có LiDAR chạy được. LiDAR xe 5 hỏng từ 25/12, nên dùng xe khác.
- Camera mở được bằng Python 3. Xe `nano-4gb-jp451` **chưa kiểm phần này**; bước 2 sẽ cho biết.
- **Không bật ROS và tắt mọi kernel notebook.** Chương trình đọc thẳng LiDAR, motor và camera.

## 1. Chép lên xe

Trên laptop, trong thư mục repo:

```powershell
$xe = 'jetson@nano-4gb-jp451'
```

```powershell
scp .local\bai3-20261226-1154.zip "${xe}:~/"
```

```powershell
ssh $xe 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/bai3 && cd ~/Dekisugi/bai3 && python3 -m zipfile -e ~/bai3-20261226-1154.zip . && sha256sum --quiet -c SHA256SUMS && echo OK'
```

Phải thấy `OK`. Các lệnh sau chạy **trên xe**, trong `~/Dekisugi/bai3`.

## 2. Xe đứng yên trước đèn

Đặt xe thẳng hướng đèn, camera cách vạch qua đường 0,5 đến 0,8 m. Lệnh này không mở motor:

```bash
python3 decide_drive.py --duration 60
```

- ☐ Đèn đỏ: có dòng `LIGHT approach red_ahead red`.
- ☐ Đẩy tay xe tới cách vạch khoảng 0,35 m: `LIGHT hold stop_red`.
- ☐ Đèn xanh: `LIGHT go green_go`.
- ☐ Dòng cuối: `Camera` từ 10 Hz trở lên, `sweeps` từ 7 Hz trở lên.
- ☐ Đưa tay trước, trái, phải: `front`, `left`, `right` giảm đúng bên.
- ☐ Chép `logs/camera_*.avi` về xem: ảnh không ngược, thấy trọn đèn khi xe dừng ở vạch.

Không đạt thì gửi thư mục `logs` cho Claude, chưa chạy tiếp.

## 3. Kê bánh hổng, trước đèn

```bash
python3 decide_drive.py --drive --speed 0.15 --duration 60
```

- ☐ Đỏ thì bánh đứng, xanh thì bánh quay. Thử 5 lần, không lần nào quay khi đèn đỏ.
- ☐ Lấy tay che kín camera **không** làm xe dừng: ảnh đen vẫn là ảnh. Đừng dùng cách này để dừng xe.

## 4. Chạy trên sa bàn

Có người đứng cạnh, sẵn sàng nhấc xe. Dừng bằng Ctrl+C.

```bash
python3 decide_drive.py --drive --speed 0.15 --duration 60
```

- ☐ 5 lần đỏ rồi xanh, dừng trước vạch cả 5.
- ☐ Tăng lên `--speed 0.3`, làm lại. Chỉ tăng khi mức trước không lỗi.

Lượt thi chạy nền, rớt Wi-Fi vẫn chạy và tự dừng sau 290 giây (lượt Bài 3 tối đa 5 phút):

```bash
setsid nohup python3 -u decide_drive.py --drive --speed 0.3 --duration 290 > logs/luot1.txt 2>&1 &
```

Dừng sớm: `pkill -TERM -f '[d]ecide_drive.py'`. Khẩn cấp: nhấc xe, tắt nguồn. Nếu báo thiếu thư mục `logs` thì chạy `mkdir -p logs` trước.

## 5. Thử khe hẹp

Phần lách khe (`arc_narrow` trong log) là mới và **chưa chạy trên xe**. Thử riêng, ở 0,15 m/s:

- ☐ Vật cao, chừa khe 32 cm trên đường 40 cm: 3 lần, không chạm.
- ☐ Giảm còn 30, rồi 28 cm. Dừng lại ở mức đầu tiên có chạm.

Xe chạm vật khi đang `arc_narrow` thì thêm `--no-narrow` vào lệnh: xe trở lại cách cũ, gặp khe hẹp thì quay ra.

**Lái theo số đo 26/12:** chương trình tự đổi lệnh lái theo cách xe thật phản ứng (đo từ 8 lượt LiDAR trên sa bàn thi). Xe rẽ yếu hơn hẳn mong muốn thì thêm `--old-steer` để về cách gửi lệnh cũ.

## Log

| File trong `logs` | Có gì |
|---|---|
| `decision_noros_*.jsonl` | Mỗi vòng quét: 360 khoảng cách LiDAR, trạng thái đèn, giờ của ảnh đã dùng, quyết định, lệnh gửi motor |
| `camera_*.jsonl` | Mỗi ảnh: giờ, màu đèn, khoảng cách vạch |
| `camera_*.avi` | Ảnh gốc 5 hình mỗi giây, khoảng 40 MB mỗi lượt |

`inputs.camera` trong hai file `.jsonl` là cùng một số, nên đối chiếu được từng quyết định với từng ảnh. Lúc chờ đèn, LiDAR vẫn được ghi. Định dạng BTC muốn thì chưa biết.

## Thấy gì thì làm gì

| Thấy | Làm |
|---|---|
| `camera_lost` ngay từ đầu | Tắt kernel notebook; `sudo systemctl restart nvargus-daemon`; chạy lại |
| `CAMERA STOPPED` giữa chừng | Xe đứng yên tới hết lượt. Dừng rồi chạy lại chương trình |
| Đứng mãi ở `red_light` dù không có đèn | Xem `lamp` trong `camera_*.jsonl` để biết vật đỏ nào; cất vật đó nếu được |
| Không dừng ở đèn đỏ | Xem video: đèn có bị vách che hoặc nằm ngoài ảnh không |

## Kết quả thử

**Trên bản ghi camera thật của xe 5 (24/12), phát lại trên laptop, 177 lượt:**

- 7 lần gặp đèn đỏ: giữ xe cả 7. Ở 3 lần có quay cảnh đèn đổi màu, xe được thả khi đèn xanh.
- Không giữ nhầm lần nào.
- Bản đầu tiên bỏ lỡ một đèn đỏ và giữ nhầm vì **túi đỏ trên bàn cạnh sa bàn**. Đã sửa, nhưng sửa trên chính các bản ghi này, nên trên xe có thể kém hơn.

**Trên mô phỏng:** dừng đúng 6/6 lượt có đèn đỏ. Chạy trọn chương trình trên Linux với LiDAR, camera, motor giả: đỏ thì dừng, xanh thì đi, mất camera thì đứng yên.

**Khe hẹp, trên mô phỏng** (đường 40 cm, xe rộng 18 cm, tốc độ tối đa 0,3 m/s, thêm một nhóm 0,5):

| Khe | Trước | Sau khi thêm phần lách khe |
|---|---|---|
| 28 cm | 1/8 | 38/38 |
| 26 cm | 0/8 | 28/30 |
| 24 cm | – | 8/38, còn lại xe từ chối |
| 22 cm | – | 0/12, xe từ chối, đúng như mong muốn |

"Sau" gồm cả các lượt cho xe phản ứng chậm, lái lệch 2°, LiDAR nhiễu gấp ba. 206 lượt của bản cuối (gồm 48 lượt hai vật so le và 40 lượt đặt vật ngẫu nhiên) không va chạm lần nào. Một bản thử trước đó có va góc vách 2 lượt ở 0,3 m/s; đã sửa bằng cách chỉ chạy nhanh khi mỗi bên còn từ 8 cm.

**Chưa biết:** tốc độ xử lý trên Jetson, camera của xe thay thế, chiều cao vách có che đèn không.

## Giới hạn

- **Cua phải gấp từ đường ngoài vào nút có đèn thì có thể vượt đỏ.** Đèn của nhánh đó treo bên phải, ngoài khung ảnh cho tới khi xe qua vạch. Mô phỏng vượt đỏ 2/3 lượt.
- Khe hẹp hơn 26 cm thì xe thường từ chối và quay ra. Hai vật so le cách nhau dưới 70 cm, mỗi vật chừa 28 cm, thì cũng vậy; chừa 30 cm thì qua được 23/24 lượt.
- Đèn đang tắt được coi như không có đèn.
- Không đọc biển báo, không đỗ xe, không biết tuyến phải đi.
