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
