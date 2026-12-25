# Bàn giao JetRacer 5, bản V10 (LIVE_JET5_SIGNS_10)

Viết ngày 25/12/2026, dựa trên `records (7).zip`, mã nguồn V10 và ba ảnh Huy vẽ. Cập nhật cùng ngày theo câu trả lời của Huy, tệp SVG sa bàn và 11 video ngoài. Chưa có V11. Tài liệu này không kèm thay đổi nào trong mã điều khiển.

Mỗi nhận định thuộc một trong bốn loại:

| Nhãn | Nghĩa |
|---|---|
| **Đo được** | Có trong telemetry, video hoặc ảnh dừng của lượt chạy V10 trên xe |
| **Trong code** | Đọc từ mã nguồn V10, có dẫn tệp và dòng |
| **Suy luận** | Giải thích hợp lý từ log và code, chưa được thử riêng để chứng minh |
| **Đề xuất** | Chưa viết mã, chưa thử. Mọi con số đi kèm là điểm khởi đầu, không phải số đo |

## 1. Tóm tắt

1. **Xe bẻ lái gần hết cỡ ngay khi bắt đầu rẽ.** Ở cả năm lần rẽ, lệnh lái tăng từ gần 0 lên trên 0,75 trong 0,24–0,38 giây, khi góc quay ước lượng mới dưới 1°. V10 chưa có bước chủ động lấy rộng trước khi cua. Điều này khớp với phản hồi của Huy rằng xe cắt góc trong.
2. **Ba lần xe tự dừng có ba nguyên nhân khác nhau**, nên một chỉnh sửa chung cho góc lái sẽ không xử lý hết:
   - `185244`: góc đảo ra khỏi ảnh khi biển trái vẫn còn rõ, xe dừng vì `corner_lost`.
   - `185325`: xe quay khoảng 94° nhưng trước mặt vẫn là lề đỏ trắng, dừng vì `turn_exit_blocked`.
   - `185542`: xe kết thúc cua quá sớm, ở khoảng 69°, trong khi còn hướng ra lề đỏ. Mạng bám làn đánh lái phải rồi xe chạy vào vùng đỏ.
3. **Lấy rộng sẽ làm góc đảo ra khỏi ảnh sớm hơn.** Vì vậy phải làm phần nhớ góc trước, hoặc làm cùng lúc với phần lấy rộng.
4. **V10 không dừng khi gặp đèn đỏ.** Theo ghi chú thể lệ trong repo, vượt đèn đỏ hủy toàn bộ lượt chạy. Huy yêu cầu đưa đèn xanh và đèn đỏ vào, nên việc này đã lên nhóm đầu.
5. **Luật mới: không còn bắt buộc đi bên phải.** Xe được chạy giữa đường và lấn vạch vàng, theo Huy báo ngày 25/12.
6. **Các bản trước V10 chạm vạch ở nhiều góc.** Khoảng một nửa số chỗ chạm là lúc xe chỉ bám đường, ôm quá sát đảo bên phải. Mọi chỗ chạm thấy được đều ở phía trong cua hoặc phía đảo. Xem [video-cham-vach.md](video-cham-vach.md).
7. **Giữ làn phải thì gần như chắc chắn cắt góc (tính toán).** Với bán kính nhỏ nhất đã đo, cua từ làn phải thiếu khoảng 2 cm. Cũng cua đó nhưng xuất phát từ giữa đường ngoài thì dư khoảng 8 cm. Xem mục 2.2.
8. **Chưa có video ngoài của V10**, nên chưa biết V10 còn chạm ở đâu.

## 2. Mục tiêu và cách đọc ba ảnh

Mục tiêu là cả thân xe và bốn bánh qua cua mà không cắt góc đảo, không cán mép trắng, không chạm chân biển hay trụ đèn.

| Ảnh | Nét | Ý nghĩa |
|---|---|---|
| [03-cat-goc.png](hinh/03-cat-goc.png), [02-cua-hep-va-cua-rong.png](hinh/02-cua-hep-va-cua-rong.png) | Đỏ | Đường vào cua quá hẹp, cắt qua góc đảo K6-1, K5, K3-1, K2-4 hoặc K3-4 |
| [02-cua-hep-va-cua-rong.png](hinh/02-cua-hep-va-cua-rong.png), [01-mo-cua-va-lui.png](hinh/01-mo-cua-va-lui.png) | Vàng | Phương án ưu tiên: đi ra phía đối diện hướng rẽ, rồi vào nhánh bằng một cung rộng |
| [01-mo-cua-va-lui.png](hinh/01-mo-cua-va-lui.png) | Xanh dương | Phương án dự phòng khi đã quá sát góc: dừng, lùi có đánh lái để xoay thân xe, rồi tiến lại |

Ba ảnh cho biết hình dạng quỹ đạo mong muốn. Chúng không phải tọa độ đo và không ghi kích thước.

### 2.1. Luật làn đường, theo Huy ngày 25/12/2026

- BTC đã bỏ yêu cầu đi trong làn phải. Đường có vạch vàng cũng không bắt buộc đi bên phải.
- Xe được chạy giữa đường và được lấn vạch vàng.
- Tôi chưa thấy văn bản của BTC. Nên giữ lại tin nhắn hoặc thông báo gốc để dùng khi có tranh luận điểm.
- Mép trắng, đảo gạch chéo, vùng đỏ, chân biển và trụ đèn vẫn phải tránh.

### 2.2. Kích thước từ tệp SVG

Nguồn: [sa-ban-7x3m.svg](sa-ban-7x3m.svg), tỉ lệ 1:1 theo mm. Đây là bản vẽ, chưa đo lại trên tấm in.

| Phần | Kích thước |
|---|---|
| Toàn tấm | 7000 × 3000 mm |
| Đường vòng ngoài, giữa hai mép trắng | 600 mm, vạch vàng ở giữa rộng 30 mm |
| Đường giữa và bốn nhánh dọc | 400 mm, không có vạch vàng |
| Hai giao lộ A và B | 400 × 400 mm |
| Sáu đảo K1–K6, tính cả viền | 1566,67 × 500 mm |
| Góc bo của đảo ở đường ngoài | bán kính 250 mm |
| Viền trắng | 50 mm |
| Vạch đi bộ | 8 vạch, mỗi nhánh của A và B một vạch, dày 100 mm, mép gần cách giao lộ khoảng 150 mm |
| Vạch dừng | Lớp "Stop bars" trống, sa bàn không in vạch dừng |
| Tâm giao lộ | A (2516,7; 1500), B (4483,3; 1500) |

Tệp có lớp ẩn ghi vị trí biển, đèn và vật cản mẫu. BTC tự bố trí trong ngày thi, nên không được viết cứng các vị trí này vào mã.

**Khoảng hở của thân xe tới góc trong (tính toán, chưa đo trên xe).** Giả định: xe rộng 180 mm, rẽ 90° bằng một cung tròn, lái đủ góc ngay từ đầu. Số âm nghĩa là cắt qua góc.

| Cách vào cua | Bán kính 0,42 m | 0,50 m | 0,60 m |
|---|---:|---:|---:|
| Từ giữa làn phải của đường ngoài vào giữa nhánh | −2,4 cm | −5,7 cm | −9,8 cm |
| Từ **giữa đường ngoài** vào giữa nhánh | +7,9 cm | +4,9 cm | +1,0 cm |
| Từ giữa nhánh ra làn phải của đường ngoài | −2,4 cm | −5,7 cm | −9,8 cm |
| Từ giữa nhánh ra **giữa đường ngoài** | +7,9 cm | +4,9 cm | +1,0 cm |
| Trong giao lộ A hoặc B, giữa đường sang giữa đường | +1,9 cm | −1,4 cm | −5,6 cm |
| Trong giao lộ, lệch ra ngoài 7 cm trước cua và 4 cm sau cua | +9,6 cm | +6,3 cm | +2,2 cm |

0,42 m là bán kính nhỏ nhất ở trục sau, đo ngày 19/12 qua ROS. Chưa biết mức lái 0,80 của notebook cho bán kính bao nhiêu, vì vậy phải đo ở phương án 0.

Ba điều rút ra:

1. Ở đường ngoài, **chỉ cần chạy giữa đường** đã đổi từ cắt góc sang còn dư. Đây là bước rẻ nhất.
2. Trong giao lộ 400 mm, chạy giữa là chưa đủ. Vẫn cần lấy rộng vài cm, nhưng mỗi bên xe chỉ còn khoảng 11 cm, nên không thể mở rộng như ở đường ngoài.
3. Khi vào nhánh 400 mm, góc ngoài của đầu xe chỉ còn cách mép đối diện khoảng 7–8 cm khi ra giữa nhánh, và 3–5 cm ở các phương án lệch ngoài (giả định mũi xe trước trục sau 20 cm). Lấy rộng quá sẽ chạm phía ngoài.

## 3. Kết quả chạy thật

Nguồn là `records (7).zip`: 6 lượt AUTO và 13 nhịp BACKUP. Số liệu từng lượt nằm trong [sessions.csv](sessions.csv). Mọi lượt đều ghi `live_build = LIVE_JET5_SIGNS_10`, ga AUTO từ 0,100 đến 0,120. `t` là `elapsed_seconds` trong telemetry, `#` là `sample_index`, cũng là số khung hình trong video.

### 3.1. Sáu lượt AUTO

| Lượt | Diễn biến đo được | Kết thúc |
|---|---|---|
| `185244` | Thấy biển trái, vào `align` lúc t = 5,53 s. Góc đảo được ghi lần cuối lúc 6,13 s | `corner_lost`, có ảnh dừng |
| `185256` | Biển trái ở gần. Rẽ trái theo nhánh `perimeter` từ 1,65 đến 8,64 s, rồi về `lane` | Không có ảnh dừng, log không ghi lý do |
| `185325` | Rẽ phải từ 13,16 s. Góc quay ước lượng cuối là 93,85° | `turn_exit_blocked`, có ảnh dừng |
| `185400` | Rẽ phải từ 11,88 s, vào `exit` lúc 19,15 s ở 68,6° | Không có ảnh dừng, log không ghi lý do |
| `185507` | Rẽ trái từ 3,52 đến 10,00 s, sau đó mạng bám làn lái đến 25,38 s | Không có ảnh dừng, log không ghi lý do |
| `185542` | Đi thẳng qua giao lộ, rồi rẽ trái từ 31,14 đến 39,15 s | `red_zone`, có ảnh dừng |

Ba lượt không có ảnh dừng có thể do người vận hành bấm STOP. Đây là suy luận, telemetry không có cột lý do dừng.

### 3.2. Góc lái khi rẽ

| Lượt | Hướng | Thời gian để lệnh lái vượt 0,75 | Góc quay lúc đó | Thời gian đến 54° | Tốc độ quay ở mức lái 0,80 |
|---|---|---:|---:|---:|---:|
| `185256` | trái | 0,25 s | 0,1° | 5,50 s | 10,5°/s |
| `185325` | phải | 0,38 s | 0,8° | 5,60 s | 10,4°/s |
| `185400` | phải | 0,24 s | 0,1° | 5,63 s | 10,1°/s |
| `185507` | trái | 0,26 s | 0,4° | 4,99 s | 11,3°/s |
| `185542` | trái | 0,37 s | 0,2° | 6,12 s | 9,4°/s |

Góc quay do code ước lượng từ chuyển động của ảnh, không phải số đo của cảm biến góc. Lệnh lái là giá trị chuẩn hóa, không phải góc bánh tính bằng độ.

Góc lái lớn không chỉ đến từ lúc rẽ theo biển. Trong `185507`, khi đang ở `lane`, lệnh lái lên tới −0,849 lúc t = 17,76 s (mạng cho −0,792). Có 31 trên 119 mẫu `lane` của lượt này vượt 0,5.

**Dấu hiệu sát góc trong.** Ở `185256` khung #69–#76 ([ảnh](hinh/log-185256-re-trai.jpg)) và `185507` khung #60–#96 ([ảnh](hinh/log-185507-re-trai.jpg)), mép trắng của đảo bên trái chạy xuống tận đáy ảnh, gần đầu xe. Hình ảnh này phù hợp với phản hồi cắt góc, nhưng không chứng minh bánh đã cán vạch hay xe đã chạm.

### 3.3. Ba lần dừng

**`185244`, mất góc đảo** ([chuỗi ảnh](hinh/log-185244-mat-goc.jpg), [ảnh dừng](hinh/stop_corner_lost_1800.jpg))

- Đo được: góc đảo dịch dần ra mép trái, từ x = 88 px (#36) đến x = 44 px (#49). Từ #50 không còn tọa độ góc. Biển trái vẫn được đọc ở mọi mẫu, cao từ 60 lên 68 px.
- Trong code: khi đã từng thấy góc, V10 chỉ chấp nhận góc ra khỏi ảnh nếu góc đã xuống tới hàng 45 trên ảnh 160×90, hoặc thỏa một điều kiện phụ chặt hơn ([jet5_signs.py:474](../../runtime/jet5_signs.py)–488). Quá 1 giây không thấy góc thì dừng ([jet5_signs.py:352](../../runtime/jet5_signs.py)–357).
- Suy luận: vị trí cuối được ghi là hàng 44 (176 px chia 4), thiếu một hàng. Telemetry chỉ khoảng 8 mẫu/giây trong khi vòng điều khiển khoảng 23 khung/giây, nên có thể có khung không được ghi.
- So sánh đáng chú ý: lượt `185256` ngay sau đó bắt đầu ở vị trí nhìn gần giống (biển ở x = 526 px, cao 72 px). Trạng thái được xóa khi bấm AUTO lại nên xe không còn nhớ góc cũ, đi vào nhánh `perimeter` sau 0,65 giây và rẽ được. Vậy xe có đủ thông tin để rẽ, nhưng cách dùng thông tin cũ đã làm nó dừng.

**`185325`, thấy lề đỏ ở lối ra** ([chuỗi ảnh](hinh/log-185325-loi-ra.jpg), [ảnh dừng](hinh/stop_turn_exit_blocked_3325.jpg))

- Đo được: từ 54° đến khoảng 66° không có cờ `border_across_exit`. Cờ bật lúc t = 20,16 s, ở 66,8°, và giữ đến khi dừng ở 93,85°.
- Trong code: V10 chỉ cho thoát cua khi đã quay ít nhất 68° và có 2 khung liên tiếp không thấy lề chắn. Đến 94° mà vẫn thấy thì dừng ([jet5_signs.py:321](../../runtime/jet5_signs.py)–333).
- Suy luận: ảnh cho thấy xe đi hết nhánh ngắn cạnh đảo K2-4 rồi gặp đường vòng ngoài. Lề đỏ khi đó nhiều khả năng là mép xa của ngã T kế tiếp, không phải vật chắn lối ra. V10 không phân biệt được hai trường hợp. Lệnh dừng vẫn là lựa chọn an toàn.

**`185542`, thoát cua quá sớm** ([chuỗi ảnh](hinh/log-185542-vung-do.jpg), [ảnh dừng](hinh/stop_red_zone_7694.jpg))

- Đo được: vào `exit` lúc 39,15 s ở 68,8°, trong khi lề đỏ vẫn chạy ngang trước xe. Mạng bám làn đánh phải tới +0,41 lúc 40,51 s, rồi trái −0,39 lúc 42,02 s. Mẫu cuối lúc 44,39 s, sau đó dừng vì `red_zone`.
- Trong code: phép kiểm tra lề chỉ chạy ở giai đoạn `turn` ([jet5_signs.py:322](../../runtime/jet5_signs.py)). Sau khi thoát, V10 không kiểm tra lại.
- Tính lại trên video bằng chính hàm `_border_across_exit` của V10: lúc 39,00 s, vùng trái ảnh chỉ có 8 cột chứa lề, dưới ngưỡng 12 ([dòng 193](../../runtime/jet5_signs.py)), nên hàm báo trống. Từ 39,26 đến 43,25 s, mọi khung được tính lại đều báo có lề chắn. Quyết định thoát sai vì đến sớm khoảng 0,1–0,25 giây.
- Video có chữ đè và đã nén, nên kết quả tính lại có thể lệch nhẹ so với lúc chạy trên xe.

Hai lượt `185507` và `185542` có `edge_preview = False` ở mọi mẫu. Các phép tránh đảo và lề từ xa của V10 (`red_curve`, `island_*`) vì thế không hoạt động trong hai lượt này.

### 3.4. Mười ba nhịp lùi

- Đo được: mỗi nhịp ghi 5 mẫu trong 0,40–0,43 giây, lái 0, ga −0,10.
- Đo được từ [ảnh đầu và cuối của từng nhịp](hinh/log-lui-13-nhip.jpg): xe có dịch lùi. Sau chuỗi từ `185424` đến `185452`, vạch đi bộ hiện ra trước xe và biển trái xuất hiện lại từ nhịp `185443`.
- Lượt AUTO `185507` bắt đầu ở góc nhìn tương tự và rẽ trái được. Như vậy, lùi để lấy lại tầm nhìn đã có hiệu quả ít nhất một lần, với người bấm từng nhịp.
- Chưa đo: quãng lùi mỗi nhịp và khoảng trống phía sau. Chưa có lần nào lùi có đánh lái.

### 3.5. Đánh giá của Huy, không suy ra từ log

- Nhận biển trái, phải, thẳng và đi theo biển đã tốt. Giữ phần này làm mốc.
- Biển cấm chưa được thử có chủ đích.
- Đèn đỏ và đèn xanh chưa được nhận diện ổn định trên xe.
- Vài lượt Huy cho ngưng để đổi vị trí. Huy không nhớ chắc lượt nào, nên lý do kết thúc của `185256`, `185400` và `185507` vẫn chưa xác nhận.
- Riêng bản V9 có một ảnh dừng `stop_no_entry_ahead_4463.jpg` trong `records (6).zip`, khớp với cuối video `1798166127552`. Nhánh dừng vì biển cấm như vậy đã kích hoạt ít nhất một lần trên xe, nhưng chưa có loạt thử để biết có ổn định không.

## 4. Hành vi hiện có trong code V10

| Giai đoạn | Việc xe làm | Vị trí |
|---|---|---|
| `approach` | Đã xác nhận biển, giới hạn lái ngược hướng rẽ | [jet5_signs.py:711](../../runtime/jet5_signs.py) |
| `align` | Lái nhẹ ra xa góc đảo: tối đa 0,30 khi góc còn trong ảnh, 0,08 khi mất góc | [jet5_signs.py:691](../../runtime/jet5_signs.py)–698 |
| `advance` | Giữ lái thẳng 0,65–1,45 giây để bánh trong qua góc | [jet5_signs.py:398](../../runtime/jet5_signs.py)–408 |
| `turn` | Yêu cầu lái 0,80 đến 54°, sau đó 0,52, hoặc 0,70 nếu thấy lề chắn | [jet5_signs.py:334](../../runtime/jet5_signs.py)–336 |
| `exit` | Giữ lái nhỏ 0,60 giây rồi trả cho mạng bám làn | [jet5_signs.py:528](../../runtime/jet5_signs.py)–531 |
| BACKUP | Lái 0, ga −0,10 trong 0,45 giây, cần người xác nhận phía sau trống | [generate_notebook.py:1759](../../generate_notebook.py)–1785, 2277–2293 |

`align` là mầm của phương án vàng, nhưng yếu. Lệnh lái ra xa lớn nhất trong log là 0,24 (`185400`), và nó gần như mất khi góc ra khỏi ảnh.

**Những phần còn giữ luật làn phải cũ và sẽ cản xe chạy giữa hoặc lấy rộng:**

- `yellow_drift` kéo xe sang phải khi quá gần vạch vàng, thấy lề ở bên phải: đặt ở [jet5_lane.py:386](../../runtime/jet5_lane.py)–393, tác động lên lái ở 459–463.
- `left_border_drift` và `right_bend` kéo xe sang phải khi thấy lề đỏ bên trái: đặt ở 377–384, tác động ở 464–480.
- `opposite_lane` coi việc nằm bên trái vạch vàng là lỗi, dừng xe sau 4 khung: đặt ở 375–376 và 390–391, dừng ở 417–420.
- `right_lane` được chuyển sang bộ đọc biển để hỗ trợ xác nhận làn phải: tính ở 368–378, truyền ở 396, dùng khi canh góc rẽ phải ở [jet5_signs.py:392](../../runtime/jet5_signs.py).
- Mạng bám làn học từ dữ liệu lái cũ, nên có thể vẫn ôm bên phải dù đã bỏ các phần trên. Đây là suy luận.
- Ở `approach`, V10 chỉ cho lái ra phía đối diện hướng rẽ tối đa 0,03 ([jet5_signs.py:711](../../runtime/jet5_signs.py)–716). Muốn lấy rộng sớm thì phải thay giới hạn này trong giai đoạn mới.
- `sign_post_ahead`, `corner_tight` và `corner_blocked` dừng xe khi chân biển hoặc góc nằm trước đầu xe. Giữ nguyên các chốt này.

**Đèn giao thông:** đã có model `jet5-signals.onnx` với ba lớp `traffic_light_red`, `traffic_light_green`, `traffic_light_unknown` ([jet5_preview.py:14](../../runtime/jet5_preview.py)–15), và bước đọc lại màu bằng điểm ảnh (18–42). YOLO chạy ở luồng nền, chỉ hiển thị và ghi log ([live_signs.py](../../runtime/live_signs.py)). Kết quả không đi vào lệnh ga hay lái. Riêng biển cấm có nhánh dừng `no_entry_ahead` ([jet5_signs.py:518](../../runtime/jet5_signs.py)–523), chưa thử có chủ đích trên V10.

Repo đã có sẵn phần quyết định theo đèn, lớp `Traffic` trong [jet5_preview.py](../../runtime/jet5_preview.py): thấy đỏ hoặc không rõ thì giữ, cần 3 lần đọc xanh liên tiếp ở cùng vị trí mới thả. Phần này chỉ chạy ở chế độ xem, chưa nối với ga.

## 5. Phương án chưa triển khai, theo thứ tự ưu tiên

| Thứ tự | Việc | Vì sao ở vị trí này |
|---:|---|---|
| 0 | Đo mốc V10 bằng thước và video ngoài | Thiếu mốc thì không biết bản mới tốt hơn hay không |
| 1 | Chạy giữa đường, bỏ luật làn phải cũ | Luật mới cho phép. Phạm vi nhỏ, xử lý nhóm chạm vạch khi chỉ bám đường và cho thêm khoảng hở khi cua |
| 2 | Dừng đèn đỏ, đi khi đèn xanh | Huy yêu cầu. Vượt đèn đỏ hủy cả lượt |
| 3 | Kiểm tra lại lối ra sau cua | Đã làm xe vào vùng đỏ ở `185542`. Phạm vi sửa nhỏ |
| 4 | Nhớ góc đảo trong thời gian ngắn | Đã làm xe dừng ở `185244`, và là điều kiện cần cho phương án 5 |
| 5 | Lấy rộng trước khi cua (nét vàng) | Cần nhất trong giao lộ 400 mm |
| 6 | Lùi có đánh lái (nét xanh dương) | Phương án dự phòng, rủi ro cao vì không có camera sau |

Nếu chỉ còn rất ít giờ trên sa bàn, làm 0 đến 3 trước.

Mỗi lần chỉ thay một phương án. Giữ V10 nguyên vẹn để quay lại.

### Điều kiện chung cho mọi lần thử

1. Phát lại log V10 trên laptop trước, rồi xem lệnh lái khi bánh xe kê cao, sau đó mới chạy trên sàn.
2. Ga AUTO không quá 0,12. Một người đứng cạnh xe, tay ở nút STOP. Không để ai đứng trong nhánh xe sắp vào.
3. Dán băng keo đánh dấu vị trí trục sau và hướng xe lúc xuất phát để các lượt giống nhau.
4. Quay video từ trên cao hoặc từ phía góc trong, thấy rõ bốn bánh. Bật tự ghi khi AUTO.
5. **Bấm STOP ngay** khi bánh chạm mép trắng, xe còn cách chân biển hoặc trụ khoảng 3 cm, xe hướng ra vùng đỏ, hình bị đứng, hoặc xe rẽ khác hướng biển. Sau một lần va chạm, dừng loạt thử và xem log trước khi chạy tiếp.

Các ngưỡng 3 cm, 5 lượt và 0,5 giây trong mục này là đề xuất để bắt đầu, có thể đổi sau khi đo mốc.

### Phương án 0: đo mốc V10

- **Cách thử:** chọn một cua trái và một cua phải đã có trong log. Chạy mỗi cua 5 lượt với cùng điểm xuất phát.
- **Ghi lại:** khoảng cách nhỏ nhất từ bánh trong tới mép trắng, từ thân xe tới chân biển, số lượt cán vạch, lý do dừng. Đo thêm bán kính quay ở mức lái 0,80 và 0,52.
- **Đạt:** đủ 10 lượt có video và số đo. Đây là bước đo, xe cán vạch vẫn là dữ liệu hợp lệ.

### Phương án 1: chạy giữa đường

- **Ý tưởng:** bám giữa hai mép trắng thay vì giữ bên phải vạch vàng. Vạch vàng chỉ còn dùng để nhận biết đây là đường ngoài.
- **Phần cần đổi trong bản mới:** bỏ lực kéo `yellow_drift`, `left_border_drift` và lệnh dừng `opposite_lane`. Mạng bám làn được học từ dữ liệu cũ, có thể vẫn kéo xe về bên phải. Vì vậy cần thêm phần giữ khoảng cách tới mép trắng bên phải, không chỉ xóa ba phần trên.
- **Không đổi:** chốt `red_zone`, `hatched_zone` và các chốt chân biển.
- **Thử trên laptop:** phát lại log V10. Không lượt nào dừng vì `opposite_lane`, và lệnh lái không kéo xe về phải khi xe đang ở giữa đường.
- **Thử trên sa bàn:** 3 vòng ngoài mỗi chiều, không có biển, quay video từ trên cao.
- **Đạt:** không bánh nào chạm mép trắng ở bốn góc bo K1-1, K3-4, K4-1, K6-4.
- **Không đạt:** có một lần chạm mép trắng, hoặc xe lượn qua lại quanh vạch vàng.
- **Dừng an toàn:** mất cả hai mép trắng, hoặc bất kỳ chốt dừng nào của V10.

### Phương án 2: dừng đèn đỏ, đi khi đèn xanh

**Vì sao không thể chỉ nối YOLO vào ga:**

- **Quá chậm.** Trong bản ghi YOLO trên xe đêm 23/12 (70 kết quả, `records.zip`), mỗi lần đọc mất khoảng 1,6 giây và kết quả đã cũ khoảng 1,7 giây khi tới nơi. Xe phải bắt đầu dừng trước khi có kết quả.
- **Gần như không thấy đèn.** 70 kết quả đó có 1 lần đọc đỏ, 5 lần không rõ và 0 lần xanh. Log không ghi lúc đó đèn thật có sáng hay không, nên không tính được tỉ lệ đúng. Trong video ngày 25/12, đèn ở giao lộ B có sáng xanh khoảng một giây mỗi lần ([chi tiết](video-cham-vach.md)). Một bộ đọc 1,6 giây một lần có thể bỏ lỡ.
- **Dữ liệu ít.** Trên 172 ảnh kiểm tra ngoại tuyến, sau lọc màu, đỏ đúng 15 trên 17 và báo sai 6 lần, xanh đúng 6 trên 6 và báo sai 1 lần. Sáu mẫu xanh là quá ít để tin.

**Cách làm đề xuất:**

1. **Giảm ga khi tới giao lộ**, dựa vào vạch đi bộ. Vạch đi bộ bắt đầu cách giao lộ khoảng 150 mm.
2. **Đọc màu đèn bằng xử lý màu trong vòng điều khiển**, ở vùng ảnh có đèn. YOLO chỉ dùng để đối chiếu vì chậm.
3. **Thấy đỏ:** khóa ga về 0, độc lập với phần rẽ. Muốn đứng trước vạch đi bộ thì đầu xe phải cách mép giao lộ ít nhất khoảng 250 mm. Giữ nguyên hướng biển đã xác nhận.
4. **Không rõ hoặc đèn tắt sau khi đã thấy đèn:** vẫn giữ, không đi vì hết giờ.
5. **Thấy xanh:** cần vài khung liên tiếp, ở đúng vị trí đèn đã giữ. Đèn xanh của hướng khác không được thả xe. Sau đó đi tiếp theo biển. Khi xe đã vào trong giao lộ thì không dừng giữa chừng vì đèn.
6. **Giao lộ không có đèn:** xe không được đứng chờ mãi. Cần đo xem khi nào thì đủ chắc là không có đèn.

- **Bước đầu, motor tắt:** đặt xe tại vạch đi bộ của từng hướng, ghi video với đèn đỏ, xanh và tắt, ở ba khoảng cách. Việc này cũng cho biết camera có nhìn thấy đèn treo trên khung khi xe đã ở sát giao lộ hay không. Nếu không thấy, phải dừng sớm hơn.
- **Đạt để nối vào ga:** không lần nào đọc đỏ hoặc tắt thành xanh, và đèn đỏ được nhận ở mọi khoảng cách cần dừng.
- **Thử trên sa bàn:** 10 lượt đỏ rồi chuyển xanh, 10 lượt xanh sẵn, 3 lượt đổi đèn khi xe đang tới, 3 lượt giao lộ không có đèn.
- **Đạt:** 10 trên 10 lượt đỏ dừng trước vạch đi bộ, 10 trên 10 lượt xanh đi được.
- **Không đạt:** một lần vượt đỏ, hoặc đứng yên khi đèn đã xanh ổn định.
- **Dừng an toàn:** mất hình, kết quả quá cũ, hoặc hai màu cùng xuất hiện mà không biết đèn nào thuộc hướng của xe.
- **Biển cấm:** thử 5 lượt với biển trước mặt và 5 lượt với biển của nhánh khác để bắt lỗi dừng oan.

### Phương án 3: kiểm tra lại lối ra sau cua

- **Ý tưởng:** không thoát cua chỉ vì đạt 68° và có 2 khung trống. Tiếp tục kiểm tra lề chắn trong `exit` và khoảng đầu của `lane`. Nếu lề xuất hiện lại thì rẽ tiếp theo hướng cũ hoặc dừng, không trả lái cho mạng.
- **Khi lề chỉ hiện một phần** (vùng trái ảnh có 8 cột như ở `185542`), coi là chưa chắc chắn, không coi là trống.
- **Phân biệt với `185325`:** lề chắn ngang sau một nhánh ngắn có thể là ngã T kế tiếp. Cần thêm dấu hiệu, ví dụ đã đi qua góc đảo và vạch đi bộ của nhánh vừa vào. Khi chưa phân biệt được thì dừng.
- **Thử trên laptop:** phát lại `185542`, không được trả lái cho mạng trong đoạn 39,15–43,25 s. Phát lại `185256`, `185400` và `185507`, vẫn phải thoát cua.
- **Thử trên sa bàn:** 5 lượt ở cua của `185542`, 5 lượt ở cua của `185325`.
- **Đạt:** không lượt nào vào vùng đỏ. Ở cua `185542`, thân xe song song với đường mới khi về `lane`.
- **Không đạt:** xe vào vùng đỏ, quay quá đầu, hoặc các cua đang tốt bắt đầu dừng oan.
- **Dừng an toàn:** giữ giới hạn 94° và chốt `red_zone` của V10.

### Phương án 4: nhớ góc đảo khi góc ra khỏi ảnh

- **Ý tưởng:** khi đã xác nhận biển và theo dõi góc qua nhiều khung, lưu hướng rẽ, vị trí góc cuối, thời điểm và góc quay của xe từ lúc đó. Trí nhớ này có hạn dùng ngắn theo thời gian và quãng đường.
- **Khi mất góc**, xe xử lý theo thứ tự:
  1. Nếu góc biến mất ở mép ảnh phía sẽ rẽ và trước đó đang dịch ra ngoài, coi là đã đi ngang qua góc. Giữ ga thấp và đi tiếp.
  2. Trong lúc chờ, tìm ít nhất một dấu hiệu mới trên ảnh hiện tại: biển lớn dần và dịch ra ngoài, vạch đi bộ, góc đảo đối diện, hoặc lề của nhánh sắp vào.
  3. Có dấu hiệu mới ở 2 khung liên tiếp thì mới được rẽ.
  4. Hết hạn mà không có dấu hiệu nào thì dừng, với lý do riêng để phân biệt với `corner_lost`.
- **Không được làm:** rẽ chỉ vì hết giờ. Không dùng trí nhớ nếu góc biến mất ở giữa ảnh, vì có thể bị che hoặc xe đang hướng vào đảo. Không chỉ tăng ngưỡng 1 giây hiện có, vì cách đó làm xe đi mù lâu hơn.
- **Thử trên laptop:** phát lại `185244`. Bản mới không được dừng oan ở đoạn từ 6,13 s. Phát lại năm lượt còn lại để bảo đảm không rẽ sớm hơn V10.
- **Thử trên sa bàn:** đặt xe như đầu lượt `185244`, chạy 5 lượt. Thêm 2 lượt che góc đảo khi góc còn ở giữa ảnh.
- **Đạt:** cả 5 lượt rẽ đúng nhánh, không cán vạch. Cả 2 lượt che góc đều dừng.
- **Không đạt:** có một lần rẽ mù, rẽ sai nhánh, hoặc không dừng khi bị che.
- **Dừng an toàn:** hết hạn nhớ, biển đổi hướng, mất hình, hoặc bất kỳ chốt dừng nào của V10.

### Phương án 5: lấy rộng rồi mới vào cua

- **Ý tưởng:** thêm giai đoạn `widen` giữa `approach` và `turn`. Xe lệch ra phía đối diện hướng rẽ, trả thẳng thân xe, rồi rẽ bằng một cung đều. Lệnh lái nên tăng dần thay vì lên 0,80 ngay.
- **Điều kiện bắt đầu:** biển đã xác nhận, góc đảo đang được theo dõi, và phía mở rộng còn đường trống.
- **Giới hạn độ rộng:** được qua vạch vàng. Dừng việc lấy rộng khi gần mép trắng phía ngoài, vùng đỏ hoặc đảo đối diện. Ở đường 400 mm chỉ lệch vài cm, theo bảng mục 2.2.
- **Tính theo bánh sau:** chỉ trả lái khi bánh sau phía trong đã qua góc. Video cho thấy đây là phần chạm nhiều nhất.
- **Xử lý mất góc:** dùng phương án 4. Lúc xe quay ra ngoài, góc trong chắc chắn dễ rời ảnh hơn, nên đây không phải trường hợp hiếm.
- **Thử trên sa bàn:** làm theo ba nấc.
  1. Đẩy xe bằng tay theo nét vàng, động cơ tắt, để biết góc và biển rời ảnh ở đâu.
  2. Cua trái từ đường vòng ngoài.
  3. Cua phải từ đường ngoài, rồi cua trong giao lộ B.
- **Đạt:** ở mỗi cua, 5 trên 5 lượt không bánh nào chạm mép trắng, xe vào đúng nhánh, và khoảng cách nhỏ nhất tới góc trong lớn hơn mốc ở phương án 0.
- **Không đạt:** cán vạch, chạm chân biển, vào vùng đỏ, hoặc dừng oan từ 2 trên 5 lượt.
- **Dừng an toàn:** không còn đường trống ở phía mở rộng, thấy đảo hoặc chân biển trước đầu xe, hoặc hết hạn nhớ góc.

### Phương án 6: lùi có đánh lái

- **Chỉ dùng khi** xe đã dừng và không thể tiến an toàn, ví dụ `corner_tight` hoặc `corner_blocked`.
- **Chiều đánh lái:** khi lùi, đầu xe xoay ngược chiều so với khi tiến cùng góc bánh. Muốn đầu xe quay trái thì đánh bánh sang phải khi lùi, và ngược lại. Điều này khớp số đo ngày 19/12 qua ROS trong [nhật ký chạy](../smartcity-nhat-ky-chay.md): cùng lệnh lái, tiến cho +0,303 rad/s, lùi cho −0,306 rad/s. Notebook V10 dùng đường điều khiển khác, nên **phải kiểm lại chiều lái trên xe kê cao**.
- **Bán kính:** cùng lần đo đó cho bán kính quay nhỏ nhất ở trục sau khoảng 0,42 m. Chưa biết mức lái nào của notebook ứng với con số này.
- **Quy trình mỗi nhịp:** dừng hẳn, xác nhận phía sau, đánh bánh khi xe đứng yên, lùi ngắn, dừng, trả bánh thẳng, đọc lại biển và góc từ ảnh mới. Không dùng lại hướng rẽ cũ nếu chưa thấy lại biển.
- **Phía sau xe:** camera trước không thấy được. LiDAR có thể giúp, nhưng notebook V10 không đọc LiDAR. Khi chưa có cảm biến phía sau, người đứng cạnh phải xác nhận từng nhịp.
- **Giới hạn khi thi:** theo ghi chú thể lệ trong repo, can thiệp thủ công kết thúc lượt chạy. Nút lùi hiện tại vì thế chỉ dùng khi tập, không phải cách cứu xe trong lượt thi.
- **Thử trên sa bàn:** kê cao để kiểm tra chiều quay và chiều lái. Sau đó lùi trên sàn trống phía sau ít nhất 1 m, đo quãng lùi và góc đổi của 5 nhịp mỗi bên. Cuối cùng mới thử cạnh góc đảo.
- **Đạt:** cả 5 nhịp xoay đúng chiều, không chạm gì, và xe thấy lại biển hoặc góc sau tối đa 3 nhịp.
- **Không đạt:** xoay sai chiều, lùi quá vùng đã kiểm tra, hoặc cần hơn 3 nhịp.
- **Dừng an toàn:** hết thời gian nhịp, mất hình, xác nhận phía sau hết hạn, hoặc người giám sát bấm STOP.

## 6. Giới hạn của log

- **Không thấy bánh xe.** Không thể xác nhận cán vạch, va chạm hay khoảng cách thật từ camera trước.
- **Không có video ngoài của V10.** 11 video trong thư mục gốc được lưu từ 08:16 đến 09:37, trước gói V10 lúc 09:48. Chúng cho biết các bản V6 đến V9 chạm vạch ở đâu, không phải V10.
- **Thưa hơn vòng điều khiển.** Telemetry và video ghi khoảng 8 mẫu/giây, vòng điều khiển khoảng 23–28 khung/giây. Bộ đếm trong code có thể thay đổi giữa hai mẫu.
- **Góc quay chỉ là ước lượng từ ảnh.** Không có tốc độ, quãng đường hay góc bánh thật.
- **Không ghi lý do dừng trong CSV.** Ba lượt có tên ảnh dừng, ba lượt còn lại không rõ.
- **Giờ trên xe lệch 15 giờ so với laptop.** Tên lượt `20261224_1852…` ứng với khoảng 09:52 ngày 25/12 trên laptop, đối chiếu qua thời gian tệp trong zip.
- **Không có LiDAR trong bộ log này.** Trước khi dùng định dạng này để nộp log thi, cần đối chiếu yêu cầu ở mục 8.6e của thể lệ.
- **Mẫu nhỏ.** Có năm lần rẽ ở các vị trí khác nhau, mỗi vị trí một lượt. Chưa đủ để tính tỉ lệ thành công.
- **Phát lại không thay được chạy thật.** Khi đổi lệnh lái, ảnh tiếp theo cũng sẽ khác. Phát lại chỉ cho biết quyết định trên ảnh cũ.
- **Chưa chạy lại bộ test của V10** khi viết tài liệu này, vì máy đang dùng thiếu `pytest`.

## 7. Bắt đầu phiên sau

1. Đọc [context-cho-phien-moi.md](context-cho-phien-moi.md), rồi mục 1, 2, 3.3 và 5 của tệp này.
2. Hỏi Huy các câu ở mục 8. Không sửa mã khi Huy chưa yêu cầu.
3. Đối chiếu mã trên xe với gói V10. Mã V10 trong repo hiện khớp từng byte với gói `.local/live-inference-jet5-signs10.zip`; riêng ba tệp trong `models/mobilenet_v3_small/` của repo khác gói, nên lấy model từ gói. Chưa kiểm tra bản đang nằm trên xe.
4. `live_inference.ipynb` được sinh từ `generate_notebook.py`. Sửa tệp nguồn rồi sinh lại, không sửa tay notebook.
5. Đặt tên bản mới khác V10 và giữ thư mục `~/Dekisugi/live-v10/` trên xe.

## 8. Câu trả lời của Huy và phần còn mở

| Câu hỏi | Trả lời ngày 25/12/2026 |
|---|---|
| Được lấn vạch vàng không? | Được |
| Được chạy giữa đường không? | Được. BTC đã bỏ yêu cầu đi bên phải |
| Đưa đèn lên sớm hơn không? | Có, cả đèn xanh và đèn đỏ |
| Xe chạm góc ở đâu? | Xem từ video của Huy, kết quả ở [video-cham-vach.md](video-cham-vach.md) |
| Ba lượt không rõ lý do dừng? | Có thể do Huy bấm STOP. Huy không chắc, có vài lượt cho ngưng để đổi vị trí |

**Còn mở:**

1. Còn được vào sa bàn trước ngày 27/12 không, và khoảng mấy giờ?
2. Có bắt đầu viết bản mới (V11) không? Hiện chưa viết mã nào.

## 9. Các tệp trong bộ bàn giao

| Tệp | Nội dung |
|---|---|
| [context-cho-phien-moi.md](context-cho-phien-moi.md) | Bản tóm tắt để dán vào phiên mới |
| [video-cham-vach.md](video-cham-vach.md) | Các chỗ xe chạm vạch, lấy từ 11 video |
| [sa-ban-7x3m.svg](sa-ban-7x3m.svg) | Bản vẽ sa bàn Huy gửi |
| [sessions.csv](sessions.csv) | Số liệu của 19 lượt |
| [hinh/](hinh/) | Ba ảnh Huy vẽ, ba ảnh dừng, bảy bảng khung hình từ video V10, tám bảng từ video ngoài của V6–V9 |
| [ban-goc-20261225/](ban-goc-20261225/) | Bản tài liệu trước khi sửa |
| `records (7).zip` | Log và video gốc của V10, ở thư mục gốc |
| `.local/live-inference-jet5-signs10.zip` | Gói V10 gốc, gồm model |
