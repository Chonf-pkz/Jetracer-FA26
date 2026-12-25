# Nhật ký chạy thử Smart City

Mỗi lần chạy xe tự lái trên sa bàn thì thêm một mục vào đây: lệnh, số đo, kết quả, việc sửa tiếp. Mục đích là so sánh theo ngày: sửa gì, chạy có tốt lên không, nhanh hơn không (thi có tính thời gian).

Quy ước: **"Đo trên xe"** là số lấy từ log hoặc bag của xe. **"Người chạy báo"** là điều người ngồi cạnh xe quan sát, chưa có số. **"Giả lập"** là kiểm thử trên laptop. Quãng đường và tốc độ tính từ log là **theo lệnh**, chưa phải số đo thật.

## Cách ghi một lượt chạy

1. Chạy lệnh tự lái (xem mục "Đi theo khoảng trống" trong [bat-dau.md](bat-dau.md)). Node tự ghi `~/smartcity-f1/logs/decision_<giờ>.jsonl`.
2. Tóm tắt lượt vừa chạy, trên xe:

```bash
cd ~/smartcity-f1 && python summarize_run.py
```

3. So sánh nhiều lượt (mỗi lượt một dòng trong bảng): `python summarize_run.py logs/decision_A.jsonl logs/decision_B.jsonl`.
4. Chép phần in ra vào một mục mới bên dưới, kèm mô tả cảnh đặt (vật ở đâu, cách bao nhiêu cm) và điều bạn thấy xe làm.
5. Muốn có **tốc độ thật**: ghi bag không camera bằng `record_run.py --preset smartcity_record_jetracer5_speed.json` trước khi bật node (lệnh ở mục "Đo tốc độ thật" trong [bat-dau.md](bat-dau.md)). Log hiện tại chỉ có tốc độ theo lệnh.

## Bảng các lượt chạy

| Ngày | Chế độ | Cài đặt chính | Thời gian | Dừng | Kết quả | Nguồn |
|---|---|---|---|---|---|---|
| 15/12 | `--gap --drive` | ga 0,15 / 0,12 m/s, bẻ lái tối đa 0,6, bắt đầu rẽ khi trống dưới 0,9 m | 59,8 s | 0 | né vật trước và trái, qua đoạn hẹp, đi thẳng ở 2 ngã rẽ. 8,04 m theo lệnh, 0,134 m/s theo lệnh, 39 lần đổi trạng thái mỗi phút | log `decision_20261215T095141Z.jsonl`, người chạy báo |
| 15/12 (lượt 2, chốt F1) | `--gap --drive --countdown 30`, có ghi bag | như lượt 1 | 59,9 s | 1 (`no_scan`, 0,0 s) | cảnh và hành vi xe chưa được mô tả; 23,0 lần đổi trạng thái mỗi phút | log `decision_20261215T104537Z.jsonl` |

## 15/12/2026, lượt 2: chốt F1, có ghi bag

**Chạy:** `decision_node.py --gap --drive --duration 60 --countdown 30` ở tab 4, `record_run.py --preset smartcity_record_jetracer5_decision.json --label f1drive --duration 90` ở tab 5. Cảnh và hành vi xe: **chưa có mô tả từ người chạy**.

**Đo trên xe, bag (`check_bag.py`, bag 90,00 s):**

| Topic | Số tin | Tần số | Phủ bag | Ngưng lớn nhất |
|---|---|---|---|---|
| `/scan` | 719 | 8,00 Hz | 99,7% | 0,263 s |
| `/csi_cam_0/image_raw` | 1801 | 20,01 Hz | 100% | 0,141 s |
| `/smartcity/decision` | 475 | 7,91 Hz | 66,6% (11,54 s đến 71,46 s) | **0,786 s** |
| `/cmd_vel` | 476 | 7,93 Hz | 66,6% | **0,687 s** |

Vùng cả bốn topic cùng có: 59,92 s. Camera và LiDAR ghi liên tục suốt 90 s; quyết định và lệnh lái ghi đúng đoạn xe chạy. Tem thời gian LiDAR: không lùi, không bằng 0.

**Số tóm tắt log** (`summarize_run.py`): 59,9 s, 475 quyết định, tốc độ theo lệnh 0,134 m/s, 23,0 lần đổi trạng thái mỗi phút, 1 lần dừng `no_scan` kéo dài 0,0 s.

**Điều đáng chú ý:**

1. **Node ngưng ra quyết định hai lần**, 0,624 s (giây 23,16) và 0,786 s (giây 43,13), trong khi LiDAR không có ngưng nào lớn hơn 0,263 s ở các thời điểm đó. Lệnh lái `/cmd_vel` ngưng cùng chỗ (0,522 s và 0,687 s). Tức là chính tiến trình node bị đứng.
2. **Lần dừng `no_scan` dài 0,0 s khớp với kiểu này:** tiến trình đứng quá 0,5 s, khi chạy lại bộ canh gác báo mất LiDAR vài mili giây trước khi tin LiDAR mới tới. Đây là **suy luận** từ số liệu, chưa kiểm chứng. Nếu đúng, xe nhận một lệnh dừng ngắn giữa lượt.
3. **Nguyên nhân chưa biết.** Giả thuyết: bộ ghi bag ghi camera 18,6 MB mỗi giây làm Jetson Nano quá tải, node Python 2.7 bị đói CPU. Gợi ý yếu: lượt 1 (không ghi bag) có 0 lần dừng và 485 quyết định trong 59,8 s. **Đã so (`summarize_run.py`, đo trên xe):** ngưng lớn nhất giữa hai quyết định là **0,17 s** ở lượt không ghi bag (0 lần dài hơn 0,3 s) và **0,69 s** ở lượt có ghi bag (2 lần dài hơn 0,3 s). Khớp giả thuyết, nhưng cảnh hai lượt khác nhau và chỉ có một lượt mỗi loại, nên chưa phải bằng chứng chắc.
4. **Ý nghĩa với tốc độ:** ngưng 0,8 s ở 0,15 m/s là khoảng 12 cm không có quyết định. Ở tốc độ cao hơn, quãng đó tăng theo tỉ lệ. Cần xử lý trước khi tăng tốc.

**Đối chiếu trên laptop** (`check_decisions.py`, bag `f1drive_20261215T104554Z` và log `decision_20261215T104537Z.jsonl`, dữ liệu thật của xe):

- Bag có 719 scan và 475 quyết định. **475/475 quyết định giống hệt log của node.**
- 473 quyết định khớp một scan trong bag. **2 quyết định không có scan** (`stop`, dừng `no_scan`): đây là hai lần node ngưng, xe nhận hai lệnh dừng ngắn giữa lượt (sửa lại chỗ trên: không phải một lần).
- Từ tem thời gian scan đến lúc ghi quyết định: trung vị 0,171 s, tối đa 0,834 s. Ngưng lớn nhất giữa hai quyết định 0,786 s.
- Trạng thái: `avoid_right` 236, `forward` 226, `slow` 11, `stop` 2.

**Kết luận F1:** phần ghi bag (camera, LiDAR liên tục) và liên kết từng quyết định với tem thời gian LiDAR **đạt trên dữ liệu thật**. Chưa đạt: camera chưa đi vào quyết định; định dạng log chưa đối chiếu Technical Guideline; node còn ngưng khi ghi bag.

## 15/12/2026, lượt 3: ghi bag với bộ ghi hạ ưu tiên (`nice -n 15`)

**Chạy:** như lượt 2, chỉ đổi lệnh bộ ghi thành `nice -n 15 python3 record_run.py ... --label f1drive2 --duration 90`. Bag `f1drive2_20261215T110457Z.bag` (1,67 GB). Trong `runs/` còn một bag `f1drive2_20261215T110403Z.bag` (417 MB, khoảng 22 s) là một lần bật bộ ghi trước đó dừng sớm; `check_bag.py` lúc đầu đã đọc nhầm bag này.

**Đo trên xe** (bag 89,91 s, `check_bag.py`): `/scan` 723 tin, 8,04 Hz, ngưng lớn nhất 0,217 s; camera 1798 tin, 20,00 Hz, ngưng lớn nhất 0,200 s; quyết định 478 tin, 7,97 Hz, ngưng lớn nhất 0,635 s; `/cmd_vel` 479 tin, ngưng lớn nhất 0,563 s. Vùng chung 59,83 s.

**Số tóm tắt log** (`summarize_run.py`): 59,8 s, 0 lần dừng, 25,1 lần đổi trạng thái mỗi phút, ngưng giữa hai quyết định **0,56 s ở giây 30,2** (một lần dài hơn 0,3 s). Giây 30,2 của log là giây 41,3 của bag: **đúng lúc bộ ghi đang chạy**, trong khi LiDAR và camera không ngưng quá 0,22 s.

**So ba lượt:**

| Lượt | Ghi bag | Ngưng lớn nhất | Lần dừng `no_scan` |
|---|---|---|---|
| 15/12 lượt 1 | không | 0,17 s | 0 |
| 15/12 lượt 2 | có | 0,79 s (hai lần 0,6 s trở lên) | 2 |
| 15/12 lượt 3 | có, `nice 15` | 0,56 s | 0 |

`nice` giảm chút ít nhưng không hết. Vẫn chỉ ba lượt, cảnh không giống nhau hoàn toàn.

**Giả thuyết mới, chưa kiểm chứng:** node bị chặn khi **ghi file log** lên cùng ổ đĩa đang bận ghi bag 18,6 MB mỗi giây. Trong code cũ, mỗi quyết định ghi file ngay trong vòng xử lý của node, trong khi giữ khóa; nếu một lần ghi bị hệ điều hành làm chậm vì ổ đĩa tắc, cả vòng lái đứng. Điều này khớp với việc `nice` (chỉ hạ ưu tiên CPU) không giải quyết được.

**Đã sửa (giả lập):** log quyết định ghi ở luồng nền, vòng lái không đợi ổ đĩa. Cần chạy lại trên xe để biết có hết ngưng không.

## 15/12/2026, lượt 4: ghi log quyết định ở luồng nền

**Chạy:** như lượt 3 (`nice -n 15` cho bộ ghi, `--label f1drive3`), chỉ khác là `runtime/decision_log.py` và `decision_node.py` mới: log quyết định ghi ở luồng nền. Bag `f1drive3`, 89,96 s.

**Đo trên xe, log** (`summarize_run.py`): 59,8 s, 482 quyết định (8,1 Hz), **0 lần dừng**, 21,1 lần đổi trạng thái mỗi phút, **ngưng giữa hai quyết định lớn nhất 0,28 s, 0 lần dài hơn 0,3 s**.

**Đo trên xe, bag** (`check_bag.py`): camera 1800 tin, 20,00 Hz, phủ 100%; LiDAR 723 tin, 8,05 Hz, phủ 99,7%; quyết định 482 tin; vùng chung 59,79 s. Nhưng quanh giây 18 của bag **cả ba nguồn cùng ngưng**: LiDAR 0,539 s, camera 0,252 s, quyết định 0,565 s, và thời gian ghi trừ tem thời gian của LiDAR lên tới 0,615 s. Vì log của node không có ngưng nào quá 0,28 s, đây là **bộ ghi bag bị trễ** (tin tới muộn, bị ghi dồn), không phải node.

**So bốn lượt:**

| Lượt | Ghi bag | Ghi log | Ngưng lớn nhất của node | Dừng `no_scan` |
|---|---|---|---|---|
| 1 | không | đồng bộ | 0,17 s | 0 |
| 2 | có | đồng bộ | 0,79 s | 2 |
| 3 | có, `nice 15` | đồng bộ | 0,56 s | 0 |
| 4 | có, `nice 15` | luồng nền | **0,28 s** | 0 |

Khớp giả thuyết: ổ đĩa bận làm vòng lái đứng, ghi log ở luồng nền gỡ được. Vẫn chỉ một lượt cho mỗi cấu hình.

**Còn lại:** bộ ghi bag tự nó có lúc bị trễ tới 0,6 s (giây 18). Chưa biết nguyên nhân. Đối chiếu quyết định với LiDAR dựa trên tem thời gian của tin LiDAR nên không bị ảnh hưởng, nhưng thời điểm nhận trong bag có thể lệch tới 0,6 s so với `wall_s` trong log.

## 15/12/2026, lượt 5: hiệu chỉnh tốc độ, chạy thẳng trên đoạn gần 5 m

**Chạy:** `decision_node.py --gap --drive --duration 20`, lối bên đã chặn. Log `decision_20261215T113018Z.jsonl`.

**Đo trên xe, log:** 19,7 s, 160 quyết định, chỉ `forward` suốt lượt, không dừng, khoảng trống phía trước nhỏ nhất 1,81 m, ngưng lớn nhất 0,17 s. Quãng đường **theo lệnh** 2,95 m (0,15 m/s).

**Đo trên xe, bag không camera** (`speed_20261215T113033Z.bag`, `bag_speed.py`): `/odom_raw` đi được 0,66 m trong 6,6 s xe chuyển động, tốc độ 0,099 m/s (cao nhất 0,169 m/s), lệnh tiến 6,4 s ở 0,15 m/s. **Bag chỉ có 6,4 s trong 19,7 s xe chạy**: bộ ghi được bật sau node (bag bắt đầu 11:30:33, node bắt đầu 11:30:18), nên thiếu đoạn đầu. Lượt `speed_20261215T112156Z.bag` là lượt trước có né vật, chỉ 3,2 s lệnh tiến, không dùng.

**Số thước (người chạy báo):** xe tự dừng khi hết `--duration 20`, không ai bấm Ctrl+C, mũi xe đi được **2,97 m**. Chia cho 19,7 s có lệnh lái: **khoảng 0,151 m/s, đúng bằng lệnh 0,15 m/s**. Một lượt, đã gồm thời gian tăng tốc và xe trôi sau khi dừng.

**Kết luận:** ở lệnh 0,15 m/s, tốc độ lệnh khớp tốc độ thật. **`/odom_raw` đọc thấp:** khoảng 0,10 m/s so với 0,15 m/s thật (hai lượt độc lập: 0,106 và 0,099), tức thấp khoảng một phần ba. Không dùng `/odom_raw` để tính tốc độ hay quãng đường khi chưa nhân hệ số, và hệ số chưa chắc cố định ở tốc độ khác. Dùng thước và thời gian trong log.

**Quan sát đáng chú ý:** hai lần độc lập đều cho `/odom_raw` thấp hơn lệnh: bag `drive2` (13/12) 0,106 m/s và lượt này 0,099 m/s, cùng lệnh 0,15 m/s. Nếu `/odom_raw` đúng, xe chạy khoảng 2/3 tốc độ lệnh. Nếu sai, có thể là hệ số quy đổi của bánh xe. Chỉ số thước mới phân biệt được.

**Việc phải sửa khi làm lại:** bật bộ ghi (tab 5) **trước**, đợi `Recording`, rồi mới bật node (tab 4).

## 15/12/2026, lượt 6: nấc 0,20 m/s, chạy thẳng 12 s

**Chạy:** `cruise_speed` 0,20 và `slow_speed` 0,16, `decision_node.py --gap --drive --duration 12`, lối bên chặn. Log `decision_20261215T113822Z.jsonl`.

**Đo trên xe, log:** 11,9 s, 97 quyết định, chỉ `forward`, không dừng, ngưng lớn nhất 0,17 s. Quãng đường theo lệnh 2,38 m (0,20 m/s).

**Số thước (người chạy báo):** bằng số theo lệnh, tức khoảng 2,38 m. Số này ghi theo lời người chạy "bằng số trong log", chưa có chữ số thước riêng; nếu khác thì sửa lại. Như vậy ở 0,20 m/s tốc độ thật cũng khớp lệnh (một lượt).

## 15/12/2026, lượt 1: đi theo khoảng trống trên sa bàn See & Sense

**Chạy:** `python decision_node.py --gap --drive --duration 60`, cấu hình `smartcity_gap.json` (ga 0,15 m/s khi thoáng, 0,12 m/s khi né hoặc chậm; dừng khi trống dưới 0,2 m tính từ mũi giả định; hướng rẽ tối đa ±90°). Cảnh: vật cản ở đầu và bên trái xe, sau đó đường thẳng có 2 ngã rẽ (rẽ phải hoặc đi thẳng).

**Người chạy báo:** xe né được vật, đi hết đoạn, **đi thẳng ở cả hai ngã rẽ** (không rẽ phải).

**Đo trên xe** (đọc từ log đã dán, 485 quyết định trong 60 s, khoảng 8 quyết định mỗi giây):

- Không có lần nào `stop`. Chạy đủ 60 s.
- Giây 0 đến 12,5: `forward`, trống phía trước giảm từ 2,00 xuống 0,94 m, trống bên trái giảm từ 1,50 xuống 0,43 m. Các hướng trái +45° đến +90° chỉ trống 0,04 đến 0,14 m, tức có vật sát bên trái.
- Giây 14 đến 20: xe đổi qua lại giữa `avoid_right`, `forward` và `slow` mỗi 0,1 đến 0,5 s. Các hướng phải -15° đến -90° tụt về 0,0 đến 0,1 m lúc giây 19,8 (vật sát bên phải), trống phía trước thấp nhất 0,53 m: xe đi qua một đoạn hẹp hai bên đều sát.
- Từ giây 22: hướng -15° trống 1,2 đến 2,0 m (lối mở bên phải), trống phía trước 0,7 đến 0,98 m. Xe chọn rẽ phải 5° đến 10° (lệnh lái -0,09 đến -0,17), chỉ là lách nhẹ, **không rẽ vào lối bên phải**. Khớp với điều người chạy báo.
- Lệnh lái lớn nhất đã dùng: **0,6**, đúng giới hạn (do `summarize_run.py` báo; phần log đã dán chỉ in lúc đổi trạng thái nên chỉ thấy tới 0,52). Đây là lần đầu xe chạy tới mức bẻ lái 0,6 trên xe thật, người chạy không báo bánh bị kẹt.
- Từ giây 25 đến hết, trạng thái đổi qua lại `avoid_right` và `forward` liên tục quanh mức trống phía trước 0,89 đến 0,99 m, đúng sát ngưỡng 0,9 m bắt đầu né.

**Kết luận:**

1. Né vật trước và trái chạy được trên xe thật.
2. **Ngã rẽ:** đi theo khoảng trống luôn chọn hướng ít lệch nhất, nên ở ngã rẽ nó đi thẳng. Muốn rẽ theo ý muốn cần một nguồn quyết định khác (biển báo, bám làn). Đây là thiết kế, không phải lỗi.
3. **Rung lái ở sát ngưỡng 0,9 m:** đo bằng `summarize_run.py`: **39,2 lần đổi trạng thái mỗi phút** và 39,2 lần đảo chiều lái mỗi phút. Đây là **mốc** để so sánh các lần sửa sau.

**Số tóm tắt** (`summarize_run.py`, đo trên xe từ log; quãng đường và tốc độ là THEO LỆNH, không phải số đo): 59,8 s, 485 quyết định (8,1 Hz), quãng đường theo lệnh 8,04 m, tốc độ trung bình theo lệnh 0,134 m/s. Thời gian mỗi trạng thái: `avoid_right` 29,2 s, `forward` 28,9 s, `slow` 1,7 s. Không lần dừng nào. Khoảng trống phía trước nhỏ nhất 0,48 m.

**Chưa xác minh:** xe có coi một phần thân xe là vật cản hay không (cần chạy một lần ở chỗ trống, không lái); LiDAR đến mũi xe, bề ngang xe, độ cao mặt quét LiDAR; tốc độ thật của xe; đường rộng bao nhiêu trên sa bàn.

## 17/12/2026, hai lượt từ notebook F2 (đọc lại log trên laptop)

**Đo trên xe** (từ `decision_20261217T102514Z.jsonl` và `decision_20261217T104615Z.jsonl`, `summarize_run.py`). Cả hai chạy bằng nút Tự lái của notebook, `--gap --adaptive-speed`, config `car_front_m` 0,15 lúc đó, **không có hồ sơ phanh** (`braking_limits` null, `high_speed_trial` true).

| | Lượt A (10:25Z, không theo tuyến) | Lượt B (10:46Z, theo hướng tuyến F2) |
|---|---|---|
| Thời gian | 59,8 s | 59,8 s |
| Quãng đường theo lệnh | 19,95 m | 7,76 m |
| Tốc độ lệnh trung bình | 0,334 m/s | 0,13 m/s |
| Tốc độ lệnh lớn nhất | **0,80 m/s** (5,9 s trên 0,30 m/s) | **0,80 m/s** (1,9 s trên 0,30 m/s) |
| Số lần dừng | 0 | 2: `obstacle_too_close`, `route_blocked` |
| Thời gian ở trạng thái dừng | 0 s | 33,5 s |
| Khoảng trống phía trước nhỏ nhất | 0,59 m | **0,001 m** |
| Ngưng giữa hai quyết định dài nhất | 0,19 s | 0,26 s |

Lượt B là "test số 3" bạn báo xe tự dừng và đâm. Diễn biến từ log:

- 4,6 s: dừng `obstacle_too_close`, trống phía trước 0,03 m và bên trái 0,06 m (0,3 s trước đó bên trái còn 0,12 m, lệnh 0,30 m/s, đang lái trái). Xe đã sát vật hoặc tường bên trái khi dừng; tôi chưa biết đó là vật gì.
- 26,5 s: dừng `route_blocked` ở đoạn 4, trống phía trước 0,456 m, phải 0,453 m, trái 2,0 m. Xe đứng im đến hết 60 s. Đây chính là dòng bạn chụp.
- Lúc dừng: hướng xe lệch hướng đoạn 2,9°, lệch tuyến 0,06 m, đã đi 0,77 m trên đoạn dài 2,09 m. Tức tuyến còn 1,3 m mới tới góc cua, nhưng LiDAR thấy tường chắn ngang cách mũi 0,45 m, hai bên phải sát tường 0,10 m, trái mở.
- Bộ chọn hướng chỉ cho lái trong ±45° và đòi trống từ 0,6 m trở lên (`go_distance_m`). Ở 45° phía trái trống 0,56 m nên không hướng nào đạt, xe dừng. Xe không thể quay 90° trong 0,45 m, và chưa biết bán kính quay tối thiểu của xe.

**Kết luận từ log (không phải thử nghiệm sửa):** xe dừng ở góc vì tuyến vẽ tay đặt góc cua xa hơn tường thật khoảng 0,9 m, mà đoạn chỉ chuyển theo tiến độ SLAM. Lùi (`--recover`) gỡ được kẹt này một phần: lùi 0,35 m cho thêm chỗ, nhưng bộ chọn hướng vẫn chỉ cho ±45° nên xe có thể quay lại cùng tường. Cách gốc: lập tuyến từ bản đồ (`--auto-route`) hoặc đo bán kính quay rồi hạ `go_distance_m`. Tôi đã thử một bản sửa "rẽ sớm khi gặp tường" trong `RouteFollower` và bỏ nó, vì bộ chọn hướng vẫn từ chối do giới hạn ±45°.

**Cảnh báo an toàn:** cả hai lượt lệnh lên tới 0,80 m/s dù chưa có số quãng phanh. Khoảng trống 0,001 m ở lượt B nghĩa là xe sát vật. Các lượt sau đặt 0,20 / 0,15 m/s cho đến khi có `smartcity_braking.json`.

## 17/12/2026, các lượt có lùi khi kẹt (`decision_20261217T1307*` đến `T1316*`)

**Đo trên xe** (log đọc lại bằng `summarize_run.py` và đọc từng quyết định). Cả bốn lượt `--recover`, config `creep_speed` 0,06:

| Log | Tốc độ tối đa đặt | Lệnh trung bình | Lần lùi | Số lần dừng | Đảo chiều lái/phút | Trống trước nhỏ nhất |
|---|---|---|---|---|---|---|
| T131209Z | 0,15 | 0,109 m/s | 2 | 5 | 23 | 0,02 m |
| T131416Z | 0,5 | 0,114 m/s | 3 | 6 | 23 | 0,09 m |
| T131613Z | 0,5 | 0,107 m/s | 3 | 6 | 44 | 0,19 m |

- Lùi chạy được trên xe: lượt 131613 có `state reverse`, `recovery_backup` rồi `recovery_done`, mỗi lần khoảng 3,6 s ở lệnh 0,10 m/s. Ở lần thứ ba khoảng trống sau đuôi từ 0,794 m còn 0,507 m, tức xe lùi thật khoảng 0,29 m (so với 0,36 m theo lệnh): một số đo, chưa lặp lại.
- Đặt tối đa 0,5 m/s nhưng lệnh trong log chỉ lên tới 0,30 m/s ở `forward` và 0,12 m/s khi né, vì bộ lái giới hạn tốc độ khi chưa có hồ sơ phanh. Trung bình chỉ 0,11 m/s vì xe liên tục né và lùi trong cảnh đặt vật dày.
- Mỗi lần lùi mất khoảng 5,4 s tính cả chờ 1,4 s trước đó, lùi 3,6 s và đứng 0,5 s. Sau lùi xe nhanh chóng tới cùng chỗ kẹt (ba lần lùi liên tiếp ở lượt 131613).
- Lệnh lái đảo giữa khoảng −45° và +35° ở hết lái, cứ 0,1 đến 0,5 s (ví dụ 37,4 đến 38,4 s ở lượt 131613).

**Việc đã làm:** lùi nhanh hơn (0,15 m/s, chờ 1,0 s, đứng 0,3 s), giữ phía rẽ và giới hạn tốc độ đổi lệnh lái. Xem mục "Giảm giật lái khi né" trong [bat-dau.md](bat-dau.md). Chưa thử trên xe.

## 19/12/2026: đo bán kính quay và chiều lái khi lùi (`turn_test.py`, `turn_analysis.py`)

**Chạy:** sáu lượt `turn_test.py --drive` trong `~/Dekisugi/smartcity-f2`, log về `D:\JetRacer-bags\turntest`, phân tích bằng `python tools\turn_analysis.py D:\JetRacer-bags\turntest` trên laptop. Trước đó có hai lần chạy hỏng vì xe đặt cách tường song song bên hông khoảng 0,29 m (LiDAR thấy mặt phẳng ở +90° cách 0,29 m) nên vùng canh gác ±100° dừng xe ngay; đã dời xe ra rồi mới đo.

**Đo trên xe (log + ICP của `turn_analysis.py`, mỗi giá trị một lượt):**

| Lệnh tiến/lùi | angular | v thật (m/s) | w (rad/s) | R tâm LiDAR (m) | R trục sau (m) | Góc lái | Kết thúc |
|---|---|---|---|---|---|---|---|
| +0,15 | +0,20 | 0,129 | +0,172 | 0,750 | 0,738 | 11,9° | dừng sớm ở 4,5 s (obstacle_too_close) |
| +0,15 | +0,40 | 0,134 | +0,303 | 0,443 | 0,422 | 20,2° | dừng sớm ở 3,4 s |
| +0,15 | +0,60 | 0,132 | +0,297 | 0,444 | 0,423 | 20,1° | dừng sớm ở 3,6 s |
| +0,15 | −0,60 | 0,133 | −0,296 | 0,447 | 0,427 | 20,0° | dừng sớm ở 3,3 s |
| −0,15 | +0,40 | 0,130 | −0,306 | 0,424 | 0,402 | 21,1° | đủ 4 s (time_up) |
| +0,15 | 0 | 0,127 | +0,003 | – | – | – | đủ 3 s (time_up) |

**Rút ra từ số đo (cần đọc cùng chỗ chưa chắc):**
- **Lái bão hòa ở khoảng 20°:** angular 0,4 và 0,6 cho cùng bán kính (R trục sau 0,42 m); angular 0,2 cho 11,9°. Bão hòa nằm giữa 0,2 và 0,4, chưa đo điểm giữa. Bán kính quay nhỏ nhất **0,42 m (trục sau), 0,44 m (tâm LiDAR)**, không phải 0,27 m như ước lượng ban đầu với góc 30°. Khớp con số 0,4 m mà mô phỏng đã dùng.
- Trái và phải đối xứng (−0,6 cho R 0,447 so với +0,6 cho 0,444). Chạy thẳng: w = +0,003, không lệch.
- **Khi lùi, góc bánh giữ nguyên** (`/jetracer` không đảo lái): cùng angular +0,4, tiến cho w = +0,303, lùi cho w = −0,306, bán kính 0,443 so với 0,424 m. Muốn đầu xe quay trái khi lùi phải gửi angular **âm**. `runtime/recovery.py` vẫn để `back_steer` = 0 với ghi chú "chưa kiểm chứng"; chưa sửa. Mới một cặp lượt.
- Tốc độ thật theo ICP là 0,127 đến 0,134 m/s khi lệnh 0,15, thấp hơn kết quả thước ở 15/12 (0,151 m/s). Chưa giải thích được (lượt ngắn có đoạn tăng tốc?); bán kính là tỉ số v/w nên ít bị ảnh hưởng, nhưng chưa kiểm.

**Chưa chắc:** bốn lượt tiến đều bị vùng canh gác cắt ngắn (3,3 đến 4,5 s trong 5 s), nên mỗi bán kính tính từ chưa tới 1 rad xoay. Ba kết quả 0,443/0,444/0,447 nhất quán nhưng mỗi giá trị chỉ một lượt. Góc lái = atan(L / R trục sau) dựa vào L = 0,155 m và vị trí LiDAR 0,135 m trước trục sau, hai số thước còn chưa khớp nhau (xem ghi chú trong `configs/vehicle_geometry.json`). Hai lần lỗi đầu và một lỗi ghi log đã sửa (`turn_test.py` đóng file log khi rospy còn gọi hàm nhận scan; giả lập, 18 test qua; chưa xác nhận bản sửa đã được chép lên xe trước sáu lượt trên, nhưng sáu lượt không in lỗi đó).

**Ước lượng quay đầu trên đường 0,58 m (giả lập, chưa kiểm trên xe, bằng script tạm ngoài repo, chưa có test):** mô hình xe đạp động học với R trục sau 0,42 m, thân rộng 0,18 m, dài 0,25 m hoặc 0,295 m (vì số đo thước chưa khớp). Quay **một nhịp** cần đường rộng khoảng 1,1 m: không được trên đường 0,58 m. Quay **nhiều nhịp**: 3 nhịp (thân 0,25 m) hoặc 4 nhịp (thân 0,295 m) khi cho phép xe sát vách; chừa 3 cm mỗi bên thì cả hai đều 4 nhịp. Có tường cách mũi xe 0,20 m phía trước không đổi kết quả. Đây chưa tính sai số lái và trượt bánh, nên là cận dưới.

**Đã làm tiếp (19/12, kiểm thử giả lập, chưa chạy trên xe):** tầng 2 viết thành mã trong `runtime/recovery.py`, bật bằng `decision_node.py --recover --kturn` (cách thử ở [bat-dau.md](bat-dau.md)). Mô phỏng dead end 0,58 m với các số đo trên: luật từng nhịp ngắn cần 6 đến 7 nhịp, khoảng 17 s, thân thật không chạm vách; con số 3 đến 4 nhịp ở trên là của bộ lập kế hoạch tối ưu, không phải của luật này. Tầng 3 (đi đường khác, nhớ ngõ cụt) **chưa làm**, giữ làm dự phòng vì biên chỉ khoảng 0,2 m mỗi bên.

## 19/12/2026: thử quay đầu nhiều nhịp trên xe (`--recover --kturn`)

**Chạy:** `decision_node.py --gap --recover --kturn --car-rear-m 0.157 --drive --duration 60 --countdown 10` trong `~/Dekisugi/smartcity-f2`, log `decision_20261219T100952Z.jsonl` (nằm trên xe, **laptop chưa đọc**). Lần chạy đầu bị từ chối trước khi gửi lệnh (`no_scan_before_start`, chưa bật ROS); lần hai chạy.

**Người chạy báo:** lùi tốt, xe tìm được đường đi mới. Kích thước ngõ cụt và cách dựng **chưa được ghi**.

**Đo trên xe, thứ tự trạng thái in ra từ log:** `forward` → `slow` → `avoid_left` → `stop obstacle_too_close` (trống trước 0,197 m) → lùi thẳng (`recovery_backup`, `recovery_done`) → tiến lại, kẹt lần hai (trống trước 0,19 m) → **ba nhịp quay đầu**: `reverse`, `kturn_forward`, `reverse`, mỗi nhịp kết thúc bằng `recovery_kturn_stroke_end` → `recovery_kturn_done` → `forward clear` (trống giữa 1,70 m) rồi chạy tiếp, né trái nhiều lần, hết 60 s.

**So với mô phỏng:** mô phỏng dead end 0,58 m cần 6 đến 7 nhịp; xe thật xong sau **3 nhịp**. Hai cảnh có thể khác nhau (ngõ cụt thật rộng hơn, hoặc không kín như mô hình), nên chưa kết luận mô hình quá bi quan.

**Chưa biết:** có chạm vật nào không (chỉ có lời người chạy), `kturn_turn` là trái hay phải, quãng trôi sau lệnh dừng, thời gian cả đợt. Một lượt, một cảnh.

## 19/12/2026 (chiều): so sánh các cách thoát kẹt, kiểm thử giả lập

**Vì sao làm:** người chạy báo xe tự lái, khi giữa đường bị chặn và hai bên vật cản còn khe hở xe không lọt, cố chui vào rồi không qua được, thay vì lùi và đi hướng khác. Mô phỏng (xe đạp động học với các số đo 19/12, `GapFollower` thật, va chạm thân xe với vách) **không tái hiện được cảnh đó**: khe hẹp 0,27 đến 0,34 m xe không chạm gì và qua được sau 1 đến 2 lần lùi. Nên chưa biết nguyên nhân thật trên xe (nghi: khe lọt theo hình học thẳng nhưng xe Ackermann bán kính 0,42 m không bẻ kịp).

**Một lỗi thật tìm thấy:** bộ đếm thử bị xóa khi xe tiến 3 s, nên ở ngõ cụt xe lùi thẳng, tiến chậm lại vào vách, lùi thẳng... mãi mãi (mô phỏng: 11 lần lùi trong 100 s, chưa bao giờ quay đầu hay báo hết lượt). Khớp log thật "lùi ba lần quay lại cùng chỗ". Đã sửa: phải tiến thêm ít nhất 0,6 m (ước lượng) mới xóa bộ đếm.

**Thời gian thoát (giây, mô phỏng, `kturn_after` và `ban_s` như bảng; "l" = số lần lùi hoặc quay đầu):**

| Cảnh | A: lùi thẳng | B: lùi + cấm hướng | C: quay đầu (không cấm) | D: quay đầu từ lần 2 + cấm | E: lùi 2 lần, rồi quay đầu (+ cấm) |
|---|---|---|---|---|---|
| Chặn giữa, khe trái 0,27 m, khe phải rộng (4 vị trí xuất phát) | 50, 35, 31, 37 | 45, 39, 35, 37 | 50, 35, 31, 55 | 45, 39, 35, 55 | 45, 39, 35, **37** |
| Chặn giữa, khe phải chỉ 0,70 m (3 vị trí) | 42, 32, 44 | 42, 32, 44 | 42, 32, 38 | 42, 32, 41 | 42, 32, 44 |
| Ngõ cụt 0,58 m, tường cuối cách mũi 0,2 m | **không thoát** (bỏ cuộc sau 3 lần) | **không thoát** | 40 | 33 | **33** |

**Đọc bảng:** khi còn đường khác, lùi rồi tránh hướng cũ (B) nhanh bằng hoặc hơn quay đầu sớm (C, D: ở một vị trí chậm hơn 18 s); chênh lệch giữa các cách khác thường trong vài giây, trong mô phỏng một lượt mỗi ô. Ở ngõ cụt B không thể thoát vì không còn hướng nào. Cách E (`--kturn`) gộp cả hai nên được nối vào cờ. Đây là **mô phỏng**; thời gian thật trên xe chưa đo, và khuyến nghị E có thể đổi sau khi thử.

**Chưa thử trên xe:** lệnh cấm hướng và bộ đếm mới.

### 19/12 chiều muộn: bản `kturn_after` 2 chạy trên xe chỉ lùi rồi tiến

**Chạy (người chạy báo, chưa có log):** notebook, tốc độ tối đa 0,5, né/chậm 0,2, Ga thích ứng bật, hộp "Lùi khi kẹt" bật (bản `--kturn` với `kturn_after` 2, cấm hướng 12 s). Lượt trước đó quên tick hộp này nên xe dừng `obstacle_too_close` mà không lùi (lỗi thao tác, không phải lỗi mã). Báo cáo: "xe đã lùi, tuy nhiên không thoát được chỗ kẹt, ban đầu còn quay xe thoát được, giờ chỉ lùi rồi tiến, không biết tự tìm khoảng trống".

**Chưa biết nguyên nhân thật**, vì chưa đọc log trên xe (không có `recovery_yaw_deg`/`recovery_banned_deg` trong tay). Mô phỏng ở 0,5/0,2 (xe đạp động học, một lượt mỗi ô, không phải số đo xe):

- Ngõ cụt 0,58 m: `kturn_after` 1 và 2 đều thoát (30 s, không va chạm); lùi thẳng không thoát.
- Cảnh chặn giữa với khe hẹp: bản `kturn_after` 2 + cấm ±25° có ca tệ (64 s và 66 s, 5 lần lùi). Chuỗi sự kiện cho thấy một lỗi thật: lệnh cấm chỉ chặn ±25° quanh hướng kẹt, nên xe quay sang hướng kế bên (vẫn là khe hẹp đó), kẹt lần nữa ở 37° rồi 67°, khe rộng bên phải không được chọn.
- Đã thử hai sửa: cấm rộng dần (25°, 50°, 75°) và cấm cả nửa bên đã bẻ lái. Cấm cả nửa bên làm nhiều ca không tới đích (loại). Cấm rộng dần tốt ở 0,5 m/s nhưng xấu hơn ở 0,15 m/s và có một ca thất bại (8 lần lùi, không tới đích); loại.
- **Chọn:** `kturn_after` 1 (quay đầu từ lần kẹt đầu) + cấm ±25°. Trong 7 vị trí xuất phát × 2 tốc độ không ca nào thất bại; tổng thời gian 513 s so với 536 s của `kturn_after` 2 + cấm rộng dần. Cũng là cấu hình đã chạy được trên xe sáng 19/12 (khi đó chưa có cấm hướng).

**Chưa xác minh:** nguyên nhân thật trên xe; cấu hình mới trên xe; ước lượng hướng từ lệnh ở 0,5 m/s (hệ số `speed_factor` 0,87 đo ở 0,15 m/s).

## Việc cải thiện, theo thứ tự nên làm

| # | Việc | Vì sao | Trạng thái |
|---|---|---|---|
| 1 | Chạy một lần ở chỗ trống, không lái, xem bảng hướng | Loại trừ việc xe thấy thân mình | Chưa làm |
| 2 | Đo xe: LiDAR đến mũi, bề ngang, độ lệch LiDAR, độ cao mặt quét | Số tạm `car_front_m` 0,15 và `car_half_width_m` 0,1 chưa đo | Chưa làm |
| 2b | Node ngưng 0,56–0,79 s khi ghi bag. Đã thử `nice 15` cho bộ ghi (giảm chút ít). Đã đổi ghi log sang luồng nền (giả lập); chạy lại trên xe để xem hết ngưng chưa | Thấy trong bag F1 15/12; trước khi tăng tốc | Gần xong: lượt 4 ngưng tối đa 0,28 s, 0 dừng (một lượt) |
| 3 | Hiệu chỉnh tốc độ thật: chạy một đoạn thẳng đo bằng thước, ghi bag không camera, so với `/odom_raw` | Thi tính thời gian, hiện chỉ có tốc độ theo lệnh. Bag `drive2` (13/12, giả lập đọc lại trên laptop) cho `/odom_raw` 0,106 m/s khi lệnh 0,15 m/s, chưa kiểm bằng thước | Xong ở 0,15 m/s: thước 2,97 m / 19,7 s = 0,151 m/s, khớp lệnh. `/odom_raw` đọc thấp khoảng 1/3. Cần kiểm lại ở mỗi nấc tốc độ mới |
| 4 | Tăng tốc từng nấc: 0,15 rồi 0,20 rồi 0,25 m/s, so sánh bằng `summarize_run.py` | Tốc độ quyết định thời gian thi; mỗi nấc xem số lần dừng, khoảng trống nhỏ nhất, rung lái | Chưa làm |
| 5 | Chống rung lái ở ngưỡng (giữ hướng né thêm một đoạn trước khi quay về thẳng) | Thấy trong log 15/12 | Chưa làm |
| 6 | Rẽ đúng hướng ở ngã tư (biển báo hoặc bám làn bằng camera) | Hiện luôn đi thẳng | Chưa làm |
| 7 | Giới hạn hướng rẽ còn khoảng ±45° | Xe không rẽ 90° trong vài chục cm | Chưa làm |

### Đo phanh và khoảng từ LiDAR đến mũi xe

Bài này cho hai số: xe **trôi thêm bao xa** sau lệnh dừng, và **khoảng từ tâm LiDAR đến mũi xe** (`car_front_m`, hiện là số giả định 0,15 m).

Cách làm: đặt một **tấm chắn phẳng, rộng khoảng 80 cm, cao hơn mặt quét LiDAR** vuông góc ngang lối đi, cách mũi xe khoảng 2 m. Đặt tốc độ chạy chậm bằng tốc độ chạy thường (`slow_speed` = `cruise_speed` = 0,20) để thử phanh từ tốc độ cao nhất. Chạy 12 s. Xe tiến sát, thấy hết đường nên vào `slow`, rồi `stop` khi trống phía trước dưới 0,2 m tính từ mũi giả định. Khi xe đã đứng yên, đo bằng thước: (a) từ **mũi xe** đến tấm chắn, (b) từ **tâm LiDAR** đến tấm chắn. Khi đó:

- khoảng từ LiDAR đến mũi xe = (b) trừ (a);
- đường xe trôi thêm kể từ lúc node ra lệnh dừng = (`free` phía trước ở bản ghi `stop` **đầu tiên** + 0,15 m) trừ (b). Số 0,15 m là `car_front_m` giả định; cộng nó vào chỉ để đổi `free` (tính từ mũi giả định) về khoảng cách từ LiDAR đến tấm chắn lúc dừng. Lấy `free` bằng `show_decisions.py --every 1`;
- kiểm chéo LiDAR: `free` ở bản ghi cuối cùng (xe đã đứng yên) + 0,15 m phải gần bằng (b) đo bằng thước.

Mỗi lần chạy 12 s lại tiến sát tấm chắn hơn nếu xe chưa dừng, nên chạy xong phải kiểm tra tấm chắn còn nguyên.

### Cách tăng tốc từng nấc

Sửa tốc độ ngay trên xe, không cần chép lại file (chạy trong `~/smartcity-f1`, nấc 0,20 m/s):

```bash
sed -i 's/"cruise_speed": [0-9.]*/"cruise_speed": 0.20/; s/"slow_speed": [0-9.]*/"slow_speed": 0.16/' smartcity_gap.json && grep speed smartcity_gap.json
```

Mỗi nấc: chạy cùng một đoạn sa bàn, cùng cảnh, 60 s. Chỉ lên nấc tiếp khi nấc hiện tại **không có lần dừng nào, không đâm, và rung lái không tăng**. Số 0,2 và 0,16 chỉ là ví dụ để đi từng bước nhỏ, chưa có số nào đã chứng minh là an toàn. Chưa biết xe phanh cần bao xa ở tốc độ cao hơn: đo bằng bag (`/motor/lvel`) trước khi lên quá 0,25 m/s.

### 19/12 chiều muộn, lượt 2: log của xe, và vì sao cấm hướng ngay lần kẹt đầu là sai

**Đã xác minh trên xe (log `notebook_decision_20261219T110256223965Z.log`):** lượt 0,3/0,2 m/s, hộp "Lùi khi kẹt" bật. Ba lần `recovery_backup` (lùi thẳng), rồi `recovery_exhausted` (3 lần = mặc định của bản cũ), không có `recovery_kturn` hay `blocked_direction`. Tức xe chạy **bản cũ**: `--kturn` không tới được node (nhiều khả năng `lidar_session.py` trên xe chưa được chép; chưa xác nhận bằng meta). Lúc dừng: phải 0,268, giữa 0,199, trái 0,31 m. Sau mỗi lần lùi, xe còn 0,3 đến 0,5 m phía trước, tiến lại chỗ cũ, dừng ở 0,2 m.

**Người chạy nhận xét (kèm ảnh bản đồ SLAM):** xe đứng sát một khe cửa trên vách phải, LiDAR đã quét thấy lối ra; xe cần lùi sâu hơn để thấy cả khung đường trống.

**Mô phỏng (xe đạp động học, một lượt mỗi ô, không phải số đo xe; cảnh tự dựng: phòng kín, cửa hẹp ở vách phải, xe cách vách 0,25 đến 0,3 m, 4 vị trí xuất phát):**

| Cửa rộng | lùi 0,35 | lùi 0,6 | lùi 0,8 | `--kturn` cũ (cấm ngay lần kẹt đầu) | lùi 0,6 + cấm từ lần kẹt thứ 2 |
|---|---|---|---|---|---|
| 0,36 m | 17, 10, 19, 18 | 13, 13, 20, 15 | 15, 15, 22, 16 | 58, 56, 65, 56 (hoặc 77) | 13, 13, 20, 15 |
| 0,45 m | 5, 5, 18, 5 | 5, 5, 14, 5 | 5, 5, 15, 5 | 5, 5, 51, 5 | 5, 5, 14, 5 |
| 0,30 m | gần như không thoát ở mọi chế độ (cửa gần bằng mức tối thiểu 0,26 m của bộ lái) | | | | |

**Lỗi thật trong bản `--kturn` trước:** lệnh cấm đặt ngay lần kẹt đầu cấm đúng hướng xe đang quay mặt vào, mà ở cảnh cửa hẹp đó chính là cái cửa. Xe lùi ra, thấy cửa, nhưng không được đi vào. Sửa: tham số `ban_after` (1 = chỉ cấm khi đã thử ít nhất một lần), và mặc định lùi 0,6 m thay vì 0,35 m (vẫn dừng sớm hơn nếu phía sau không đủ chỗ: biên 0,10 m).

**Cấu hình mới (`--kturn`):** lùi thẳng 0,6 m ở lần kẹt đầu, không cấm; lần thứ hai cấm hướng ±25° 12 s và quay đầu nhiều nhịp. Mô phỏng: khe hẹp (7 vị trí) 20 đến 37 s, không ca nào thất bại; ngõ cụt 37 s (cấm ngay lần đầu thì 30 s nhưng bẫy xe ở cảnh cửa). Cũng sửa một chỗ viết sai ở mục trên: `kturn_after` 1 nghĩa là lần kẹt đầu vẫn lùi thẳng, quay đầu từ lần thứ hai (bản chạy được trên xe sáng 19/12 cũng như vậy: backup rồi 3 nhịp quay).

**Chưa xác minh:** cấu hình mới trên xe; kích thước cửa trong ảnh của người chạy (chưa đo); lùi 0,6 m ở xe thật (đo ở 0,15 m/s, biên 0,10 m phía sau dựa vào LiDAR đặt ngược).

## 25/12/2026: JetRacer 5 chạy theo biển bằng camera, bản LIVE_JET5_SIGNS_10

**Chạy trên xe (`records (7).zip`, tên lượt theo giờ xe `20261224_1852` đến `1855`, ứng với khoảng 09:52 đến 09:56 ngày 25/12 trên laptop):** 6 lượt AUTO và 13 nhịp lùi, ga AUTO không quá 0,12.

- `185244` dừng `corner_lost`, `185325` dừng `turn_exit_blocked`, `185542` dừng `red_zone`. Ba lượt còn lại không ghi lý do dừng.
- Cả năm lần rẽ đều tăng lệnh lái lên trên 0,75 trong 0,24 đến 0,38 s.
- Người chạy báo xe cắt góc trong và va vào góc. Log camera trước không cho biết lượt nào.

Phân tích, thứ tự việc tiếp theo và giới hạn của log: [bàn giao V10](jet5-v10/README.md).

**Video ngoài của các bản trước V10 (11 tệp, lưu 08:16 đến 09:37 ngày 25/12):** theo giờ, video ứng với V6 đến V9. Xe chạm mép trắng ở nhiều góc đảo, luôn ở phía trong cua hoặc phía đảo bên phải. Khoảng một nửa số lần là khi xe chỉ bám đường. Chưa có video ngoài của V10. Danh sách: [video chạm vạch](jet5-v10/video-cham-vach.md).

## 25/12/2026: JetRacer 5, bản LIVE_JET5_SIGNS_11

**Chạy trên xe (`records (8).zip`, tên lượt theo giờ xe `20261224_2018` đến `2022`):** 10 lượt.

- Đèn đỏ: `201958` khóa ga từ giây 8,9 đến 19,1 rồi đi khi xanh; `202036` khóa từ giây 0,7 đến 13,0.
- Rẽ: `201811` rẽ xong. `201926`, `201958`, `202121` đang rẽ thì log dừng.
- Không rẽ được theo biển: `201849`, `202036`, `202226`. `202201` gặp biển cấm đi thẳng nhưng không rẽ phải.
- `201910` và `202105` ngắn, chỉ bám đường.
- Người chạy báo: có lượt ở góc cua phải ngắt vì xe chạm vạch. Log không cho biết bánh nào chạm.

**Tính từ ảnh (không phải nhìn thấy bánh):** V11 vào cua sớm khoảng 20 cm. Chi tiết và bản sửa: [hướng dẫn V12](jet5-v12/README.md). V12 chưa chạy trên xe.

## 25/12/2026: xe `nano-4gb-jp451` (192.168.137.188, không ROS), `tools/lidar_drive.py`

**Chạy trên xe (log trên xe `decision_noros_20261224T215700.jsonl`, giờ xe; lệnh `--drive --speed 0.8 --duration 60`):** 504 vòng quét trong 65 s (7,8 Hz).

- Lần đầu xe này tự lái bằng LiDAR. Lệnh tốc độ không vượt 0,30 m/s dù đặt 0,8; khoảng cách phía trước giảm khoảng 0,28 m mỗi giây khi lệnh là 0,30.
- Xe bám sát tường phải (LiDAR đo 0,15 đến 0,2 m), dừng `obstacle_too_close` hai lần. Lần cuối đứng yên đến hết giờ vì bản này chưa có lùi.
- Người chạy báo: vào ngõ cụt có tấm chắn thì xe không lùi (có ảnh sa bàn). Không ghi nhận có va chạm hay không.

**Bản thi (tối 25/12) chỉ mới mô phỏng, chưa chạy trên xe.** Chạy `tools/lidar_drive.py` trong mô phỏng 7×3 m của `camera_only/sim` với tấm chắn (0 đến 4) và hộp (2 đến 5) đặt ngẫu nhiên, 60 s mỗi lượt, 30 cách đặt không dùng khi chỉnh tham số:

| Bản, tốc độ đặt | Va chạm | Kẹt | Tốc độ trung bình |
|---|---|---|---|
| Trước, 0,8 | 0/30 | 0/30 | 0,253 m/s |
| Bản thi, 0,8 | 0/30 | 0/30 | 0,335 m/s |
| Bản thi, 0,5 | 0/30 | 0/30 | 0,287 m/s |
| Bản thi, 0,8, xe mô phỏng phản ứng chậm hơn | 1/30 (đang lùi, 0,03 m/s) | 0/30 | 0,348 m/s |

Ở bộ cách đặt khác dùng để chỉnh, bản trước kẹt 4/28 lượt, bản thi 0/28. Tường, hộp và xe đều là mô hình.

**Đường ROS (`tools/lidar_drive_ros.py`, tối 25/12) cũng chỉ mới mô phỏng**, 45 s mỗi lượt, cách đặt khác nữa: đặt 0,8 chạm 0/24, kẹt 1/24, trung bình 0,279 m/s. Khi giả định xe tính chậm 0,15 s và phản ứng chậm: chạm 3/78 (0,5 và 0,8 gộp lại). Python 2.7 và ROS thật chưa thử.

**Thử với xe mô phỏng tệ hơn (25/12, đặt 0,5; giả lập):** thoát ngõ cụt trong 60 s (16 lượt) và chạm khi né vật (20 lượt, 45 s):

| Xe | Thoát | Chạm khi né |
|---|---|---|
| Như mô phỏng | 16/16 | 0/20 |
| Lái lệch 3° | 13/16 | 0/20 |
| LiDAR gá lệch 3° | 15/16 | 0/20 |
| Lùi chỉ đạt 60% tốc độ | 11/16 | 0/20 |
| Bán kính quay 0,52 m | 15/16 (1 chạm) | 0/20 |
| Lệnh dưới 0,16 m/s không nhúc nhích | 11/16 | 0/20 (2 kẹt) |
| Gộp mức vừa (lệch 2°, lùi 75%, 0,48 m, trễ thêm 0,05 s, mất 35% tia) | 14/16 | 0/20 |
| Gộp mức nặng (lệch 4°, lùi 60%, 0,52 m, trễ thêm 0,12 s, mất 45% tia) | 1/16 (9 chạm) | 14/20 |
