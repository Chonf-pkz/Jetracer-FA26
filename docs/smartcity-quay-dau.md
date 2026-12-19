# Thiết kế: thoát ngõ cụt (quay đầu nhiều nhịp)

Viết 18/12/2026. Cập nhật 19/12: **tầng 2 (quay đầu nhiều nhịp) đã có mã** trong `runtime/recovery.py` (bật bằng `--recover --kturn`), kiểm thử giả lập, **một lượt trên xe 19/12 xong theo người chạy báo (3 nhịp)**; cách thử ở [bat-dau.md](bat-dau.md#quay-đầu-nhiều-nhịp-khi-kẹt-trong-ngõ-cụt---kturn). Tầng 3 bản đơn giản (nhớ hướng vừa kẹt, cấm nó 12 s và chọn hướng khác: `--avoid-blocked`) **có mã từ chiều 19/12, chỉ kiểm thử giả lập**; bản đầy đủ (đánh dấu cạnh bị chặn trên bản đồ, lập lại lộ trình) **chưa có**. Số hình học: bán kính quay và chiều lái khi lùi đã đo 19/12; các số còn lại ghi rõ bên dưới.

## Vấn đề (đã thấy trên xe)

Xe chạy tốt trên đoạn thoáng, nhưng ở cuối đường bị chặn hết thì chỉ tiến rồi lùi, không tìm được lối khác. Nguyên nhân đọc từ mã hiện tại:

- `runtime/recovery.py` chỉ lùi **thẳng** (`back_steer` 0, hướng lái khi lùi chưa kiểm chứng) tối đa 0,35 m, rồi trả quyền cho bộ lái.
- Bộ lái `GapFollower` chỉ chọn hướng trong ±90° phía trước. Khi lùi ra được 0,35 m mà đường vẫn chỉ mở phía trước thì nó lại tiến vào đúng chỗ kẹt cũ.
- Sau `max_attempts` (3) lần thì `recovery_exhausted`: xe đứng yên vĩnh viễn.
- Xe có lái kiểu ô tô (không quay tại chỗ). Muốn đổi hướng trong ngõ hẹp phải làm nhiều nhịp: lùi bẻ lái, tiến bẻ lái ngược lại, lặp cho tới khi đầu xe quay đủ.

## Thiết kế đề xuất

Ba tầng, mỗi tầng chỉ chạy khi tầng trước không thoát được:

1. **Lùi thẳng ngắn** (đã có, giữ nguyên).
2. **Quay đầu nhiều nhịp (K-turn).** Khi lần lùi thẳng lặp lại mà vẫn kẹt cùng chỗ:
   - Chọn phía quay là phía **có nhiều chỗ hơn** theo LiDAR (khoảng trống trái và phải ở các hướng ±60° đến ±90°, đo từ đầu và đuôi xe).
   - Nhịp lùi: bẻ lái hết cỡ sao cho đầu xe quay về phía đó. Nhịp tiến: bẻ lái ngược lại. Mỗi nhịp dừng khi khoảng trống phía xe đang đi, đo bằng LiDAR (trước khi tiến, sau khi lùi), xuống dưới ngưỡng, hoặc khi đã đi hết quãng tối đa của nhịp.
   - Kết thúc khi hướng phía trước thoáng lại (`free[0]` đủ lớn, hoặc có hướng đi mở ≥ `go_distance_m`), hoặc sau tối đa N nhịp thì `recovery_exhausted`.
   - Tốc độ lùi và tiến thấp (0,10 đến 0,15 m/s) và mỗi nhịp có giới hạn quãng đường.
3. **Nhớ ngõ cụt.** Ghi vị trí ngõ cụt đã gặp (tọa độ từ SLAM khi có). Khi có lộ trình (`--auto-route`, bản đồ đã lưu) thì đánh dấu cạnh đường đó là bị chặn và lập lại lộ trình qua đường khác; khi không có thì cấm bộ lái đi tiếp vào hướng đó trong một khoảng thời gian.

Mọi bước tiếp tục dùng cùng các điều kiện an toàn như lùi hiện nay: không lùi khi LiDAR phía sau không đủ chỗ (`recovery_no_room`), không chạm khi sensor lỗi, nhật ký ghi từng nhịp để chứng minh hành vi khớp lệnh (mục 8.6e).

## Cần đo trước khi viết mã (không đo thì không làm tầng 2)

| Cần đo | Vì sao | Cách |
|---|---|---|
| Chiều dài cơ sở L, chiều dài và bề rộng toàn xe | Tính được xe có đủ chỗ quay trong đường hẹp hay không | Thước |
| **Bán kính quay nhỏ nhất khi tiến** | Quyết định bề rộng đường tối thiểu để quay đầu | Cho xe chạy vòng với lái hết cỡ, đo đường kính vòng |
| **Chiều lái khi lùi**: gửi `angular` dương lúc `linear` âm, đuôi xe và đầu xe lệch về bên nào | `recovery.py` ghi rõ "hướng lái khi lùi chưa kiểm chứng". Nếu đoán sai, nhịp lùi sẽ quay ngược hướng | Thử lùi một đoạn ngắn ở chỗ trống, xe nâng bánh hoặc có người đỡ |
| Bề rộng đường trên sa bàn | Đối chiếu với bán kính quay | Thước (đường dùng trong mô phỏng là 0,8 m, **chưa xác nhận trên sa bàn thật**) |

Cập nhật 19/12: bốn số bằng thước đã có (bảng bên dưới). **Đã đo trên xe bằng `turn_test.py`:** bán kính quay nhỏ nhất 0,42 m (trục sau), lái bão hòa khoảng 20°, và **khi lùi góc bánh giữ nguyên** (đầu xe quay ngược chiều khi lùi). Số liệu và chỗ chưa chắc ở [smartcity-nhat-ky-chay.md](smartcity-nhat-ky-chay.md), mục "19/12/2026: đo bán kính quay". Ước lượng giả lập: quay đầu trên đường 0,58 m cần 3 đến 4 nhịp, một nhịp thì không được.

## Liên hệ với F4

Đây chính là ứng dụng đầu tiên đáng làm của F4 (mô phỏng hình học xe): với L, bề rộng và bán kính quay đo được, F4 tính được **bề rộng đường tối thiểu để quay đầu K-turn** và số nhịp cần, rồi kiểm tra tầng 2 trên bản đồ sa bàn đã quét trước khi thử trên xe. Nếu đường hẹp hơn mức tối thiểu thì quay đầu không khả thi và tầng 3 (lùi ra rồi đi đường khác) là cách duy nhất.

## Thứ tự làm

1. Đo bốn mục trên (khoảng 20 phút trên xe).
2. Viết tầng 2 trong mô phỏng với số đo thật, kiểm thử giả lập.
3. Thử trên xe ở chỗ trống có người đứng cạnh, rồi trong ngõ cụt thật.
4. Tầng 3 sau, khi tầng 2 chạy được.

## Phiếu đo (điền số, đơn vị mét, 1 mm, đo hai lần lấy trung bình)

Đặt xe trên mặt phẳng, bánh thẳng, trải một tờ giấy dài dưới xe. Dùng ê-ke dựng đường thẳng đứng từ điểm cần đo xuống giấy rồi đánh dấu, rút xe ra và đo bằng thước, như cách đo `car_front_m`.

| # | Số đo | Cách đo | Ghi vào | Giá trị |
|---|---|---|---|---|
| 1 | Chiều dài cơ sở L | Từ tâm trục bánh trước tới tâm trục bánh sau, nhìn từ cạnh xe | F4 và mô hình quay | ______ |
| 2 | Khoảng cách hai bánh (track) T | Từ tâm bánh trái tới tâm bánh phải ở trục trước, rồi trục sau | F4 | ______ |
| 3 | Bề rộng toàn xe W | Hai tấm thẳng áp sát hai điểm ngoài cùng (kể cả bánh, gương, dây), đo khoảng giữa hai tấm | `car_half_width_m` = W / 2 trong `configs/smartcity_gap.json` (hiện là **0,1, chưa đo**) | ______ |
| 4 | Chiều dài toàn xe | Từ điểm xa nhất phía trước tới điểm xa nhất phía sau | Đối chiếu với `car_front_m` 0,13 cộng `car_rear_m` 0,157 (đo bằng LiDAR) | ______ |
| 5 | Tâm LiDAR so với trục sau | Dây dọi từ tâm trục quay của LiDAR xuống giấy (điểm O), đo O tới tâm trục sau dọc theo thân xe, dương nếu LiDAR ở phía trước trục sau | F4 (đổi giữa tọa độ LiDAR và trục sau) | ______ |
| 6 | Lệch ngang của LiDAR | O so với đường giữa hai bánh, dương nếu lệch trái | `lidar_y_m` (hiện 0, **chưa đo**) | ______ |
| 7 | Đường kính bánh | Thước kẹp hoặc đo vòng chu vi rồi chia π | Đối chiếu tốc độ thật | ______ |
| 8 | Bề rộng đường trên sa bàn | Ở ít nhất 5 chỗ, giữa hai mép đường | Điều kiện quay đầu | ______ |
| 9 | Bán kính trong của góc cua 90° trên sa bàn | Từ tâm góc tới mép trong | F4, `go_distance_m` | ______ |

## Số đo thước (18/12, người dùng đo, chưa ai kiểm lại)

Lưu ở `configs/vehicle_geometry.json`.

| Số đo | Giá trị |
|---|---|
| Chiều dài cơ sở L | 0,155 m |
| Khoảng cách hai bánh (track) | 0,145 m |
| Bề rộng toàn xe W | 0,18 m |
| Chiều dài toàn xe | 0,25 m |
| Tâm LiDAR trước trục sau | 0,135 m |
| Lệch ngang LiDAR | 0,09 m: đọc là "từ LiDAR tới mép bên" (đúng bằng W/2, tức chính giữa), nên `lidar_side_offset_m` = 0. **Cần người dùng xác nhận** |
| Đường kính bánh | 0,068 m |
| Bề rộng đường sa bàn | 0,58 m, đều |
| Bán kính trong góc cua | không đo được |

**Ba điều rút ra từ số đo, kèm chỗ chưa khớp:**
- Nửa bề rộng xe là 0,09 m. `configs/smartcity_gap.json` vẫn để `car_half_width_m` 0,10: thử 0,09 trong mô phỏng làm đổi kết quả hai kịch bản có test (`test_smartcity_planner.py` xe qua hộp trên tuyến, `test_smartcity_route.py` tường chặn mọi hướng), nên chưa áp dụng cho tới khi hiểu vì sao và chạy lại trên xe. 0,10 dư 1 cm mỗi bên, thiên về an toàn.
- **Chiều dài 0,25 m không khớp** `car_front_m` 0,13 (đo bằng LiDAR, sai số ±0,03). LiDAR ở 0,135 m trước trục sau và L = 0,155 nên mũi xe cách trục trước 0,11 m, và đuôi xe nằm *sau* trục sau âm 0,015 m: vô lý. Một trong ba số (`car_front_m`, chiều dài, vị trí LiDAR) lệch khoảng 2 đến 4 cm. Số `car_front_m` 0,103 của lần đo bằng tấm đệm 5 cm khớp hơn. Giữ 0,13 là phía an toàn.
- Đường rộng 0,58 m, xe rộng 0,18 m: mỗi bên còn dư 0,20 m khi đi giữa đường. Với L = 0,155, nếu góc lái tối đa khoảng 30° thì bán kính trục sau tối thiểu khoảng 0,27 m, đường kính vòng quay quanh 0,54 m cộng thân xe sẽ vượt 0,58 m: quay đầu một nhịp **khó khả thi**, cần K-turn. Góc 30° là giả định, chờ đo.

## Đo tự động: bán kính quay và chiều lái khi lùi

Hai công cụ, viết 19/12, **kiểm thử giả lập, chưa chạy trên xe**:

- `tools/turn_test.py` (chạy trên Jetson, Python 2.7): một lượt chạy ngắn với lệnh cố định, ghi mọi scan LiDAR cùng lệnh. Không cần thước hay đồng hồ.
- `tools/turn_analysis.py` (chạy trên laptop, cần numpy): khớp từng cặp scan (ICP điểm-đường) để lấy tốc độ và tốc độ quay thật, rồi `R_lidar = v / w`, `R_trục_sau = sqrt(R_lidar² − 0,135²)`, góc lái = atan(L / R_trục_sau).

**Giới hạn an toàn của `turn_test.py`:** chỉ `--drive` mới phát lệnh (không có thì chỉ nghe và ghi); |linear| từ 0,10 đến 0,20; |angular| tối đa 0,60 (bằng giới hạn lái mã tự lái đang dùng); tối đa 8 s; đếm ngược tối thiểu 3 s; từ chối chạy nếu không có `/scan` trong 3 s; dừng khi có vật trong vùng ±100° theo hướng chạy gần hơn 0,30 m (tính từ LiDAR), hoặc khi mất scan 0,5 s, hoặc Ctrl+C; node `/jetracer` tự dừng xe sau 1 s nếu node chết. Mỗi lần chạy một lượt để bạn đặt lại xe.

**Chiều lái khi lùi** được suy ra so sánh hai lượt cùng `angular`, một tiến một lùi: dấu tốc độ quay ngược nhau thì xe giữ nguyên góc bánh khi lùi, cùng dấu thì `/jetracer` đảo lái. So sánh hai dấu nên không phụ thuộc việc khung LiDAR có bị soi gương hay không (đã thử bằng giả lập).

**Chọn chỗ đo:** khoảng trống đường kính khoảng 1,2 m, **có tường hoặc đồ vật trong tầm LiDAR** (3 m); sân trống hoàn toàn thì công cụ phân tích không có gì để bám và sẽ từ chối. Một người đứng cạnh xe. Chạy ngoài sa bàn hoặc trong phòng có tường đều được.

Các lượt cần chạy (mỗi dòng một lệnh trong `~/Dekisugi/smartcity-f2`, thêm `--drive` khi đã sẵn sàng): tiến 0,15 với angular 0,2; 0,4; 0,6; -0,6 (5 s mỗi lượt); lùi -0,15 với angular 0,4 (4 s, cần 0,8 m trống phía sau); một lượt thẳng tiến 0,15 với angular 0 (3 s) để so tốc độ.
