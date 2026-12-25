# JetRacer R5 – thử rẽ 90° bằng camera

Gói thử cho sa bàn một làn rộng 60 cm có hai viền cam. Cài cạnh bản clean 092128 đã có trong `/home/jetson/Dekisugi`. Gói dùng lại engine, mô hình biển, trình lấy ảnh và cấu hình camera trên xe. Các tệp bộ điều khiển R5 dùng tên riêng. Gói cập nhật cầu nối ROS để R5 có thể yêu cầu trần tốc độ theo từng phiên. Chạy lại `camera_drive_test.py --clean` để quay về bộ điều khiển trước.

**Hãy bắt đầu ở chế độ so sánh, động cơ tắt.** R5 chưa được xác minh trên Jetson hay trên xe. Bộ kiểm tra chỉ xét các biên đã nhận ra trên ảnh và một số điểm thân xe. Xe có thể lọt biên khi mất vạch, sai phép chiếu, trượt bánh hoặc trễ cơ cấu. Phần này chưa xử lý chướng ngại vật, đèn giao thông hay chọn làn phải trên đường hai chiều. Chỉ cho phép lùi tay riêng sau khi đã thoát tự lái.

## R5 revision 7 · Tiếp cận khi vạch hoặc cửa rẽ khó thấy

Lượt `121041` đứng nhiều nhất khi đã thấy biển trái nhưng chưa đủ bằng chứng cửa rẽ. R5 đọc lại nhóm vạch ngang giữa làn trên ảnh gốc và đối chiếu trong hệ tọa độ mặt sàn. Khi vạch nhất quán, xe có thể chỉnh nhẹ và tiến tối đa 0,06 m/s nếu cung hiện tại đủ trống và vạch mép còn hỗ trợ. Khi đã xác nhận cửa rồi mất dấu, xe được dùng tối đa 6 cm theo tích phân lệnh để tìm lại cửa trong ngân sách tiếp cận đang còn. Dừng khi hết quãng, khi mất vạch, hoặc khi không có cung hợp lệ. Chỉ vào cua khi cửa và cung rẽ được xác nhận lại. [Đối chiếu ảnh và log 121041](r5_offline/reports/121041.md)

Kiểm tra trước trên Jetson với motor tắt. `--capture-every 1` ghi ảnh và mask theo từng quyết định khi hàng đợi còn chỗ. `snapshot_skipped` cho biết khung không lưu được vì hàng đợi đầy. Dùng tùy chọn này trong lượt ngắn để xem vạch, biển và chuyển trạng thái.

```bash
python3 camera_drive_r5.py --tee right --speed 0.08 --capture-every 1
```

## R5 revision 6 · Biển gần nhất trong làn

Xem [đối chiếu lượt 115334](r5_offline/reports/115334.md). Log ghi `r5_revision=6` và kết quả `perception.nearest_lane_sign` trên các khung quét biển. Trước khi rẽ, chọn biển gần nhất theo chân biển trong hành lang của làn đang bám. Nếu đổi biển, yêu cầu hai quan sát nhất quán. Khi đến ngã tư, kiểm hai lần thấy vạch và quét lại cung trước khi tiến thêm ở tối đa 0,06 m/s. Hết quãng tiếp cận hoặc thiếu bằng chứng thì dừng.

## R5 revision 5 · Bám làn và vào ngã rẽ

Dòng đầu khi chạy hiện `R5 revision 5`. Với một mép liên tục, revision 5 ưu tiên cung gần thẳng đã kiểm vùng quét và giới hạn lệnh ở 0,08 m/s. Cần dữ liệu mép hiện tại. Khi chưa từng thấy hai mép ổn định gần đây, cần thêm tín hiệu segmentation hiện tại. Lọc thêm mảng phản sáng hồng gần đầu xe, giữ các mảng có dữ liệu model hoặc lõi cam đậm. Phép thử trên ảnh lượt 104907 cho lại cung tiến ở các khung 174, 181, 184 và 223. Những khung này không tạo thành chuỗi liên tục.

Với ngã rẽ theo biển, bộ điều khiển tiếp tục yêu cầu cửa nhánh có hình học xác nhận. Bộ dò xét nhiều độ nghiêng của viền thay vì chỉ dùng hàng mạnh nhất. Mỗi góc vẫn cần đoạn viền đi dọc và vùng nối nhìn thấy. Khi thu log trên Windows, có thể chép cả thư mục bằng `scp -r` ngay sau Ctrl+C. Dùng đường dẫn chương trình in ở dòng `Ghi log`.

## R5 revision 4 sau lượt 111800

Xem [đối chiếu log, ảnh, mask và odometry](r5_offline/reports/111800.md). Dòng khởi động hiện `R5 revision 4`, log ghi `r5_revision=4`. Bộ điều khiển chỉ cam kết rẽ theo biển sau khi xác nhận cửa nhánh bằng viền đường. Được tiếp cận chậm ở phần ngân sách còn lại nếu cung gần thẳng có đủ hai mép và vùng quét hợp lệ. Hết ngân sách hoặc đường bị chặn thì dừng. Khi đóng gói lượt mới, đặt điều kiện `r5_revision == 4` trong lệnh PowerShell.

## R5 revision 3 sau lượt 104907

Xem [đối chiếu ảnh, mask và lệnh](r5_offline/reports/104907.md). Phiên bản phân tích tại đây có log `r5_revision=3` và `filter_revision=4`. Giữ nguyên hai engine, cấu hình camera và điều khiển V4. Sửa sai số góc tại biên ±0,45, lọc thêm phản sáng trên sàn, xét cua có biên ngang sớm hơn 6 cm và bù chậm lái bằng các cung đã kiểm. Khi có lọc phản sáng mới, chương trình giới hạn lệnh ở tốc độ chậm.

### Bắt đầu lại khi đã bị khóa ở cua

Trong cua bị mất cung liên tục 1,6 giây, chương trình giữ ga 0 và báo `turn_reposition`. Kết thúc bằng Ctrl+C trước khi cầm hoặc di chuyển xe. Khi cần đặt lại xe, cách đơn giản nhất là dừng chương trình, đặt xe giữa hai mép rồi chạy lại.

Nếu xe **đã đứng ở làn thẳng** trong cùng phiên và Terminal báo “Làn thẳng ổn định”, có thể gõ `RESET` rồi Enter để bỏ lượt rẽ cũ và đánh giá lại từ khung tiếp theo. Xe có thể chạy ngay sau đó. Cần bốn khung mới liên tiếp, cung gần thẳng thấy hai mép ≥6 mẫu, trống ≥60 cm, không có nhánh bên, biển gần đây hoặc luật đang giữ. Vạch qua đường thẳng ở giữa được phép. Áp dụng cho cua không có luật bị khóa bởi `turn_reposition`, `turn_unverified` hoặc `turn_motion_mismatch`. Không mở khóa lỗi mất tín hiệu, sai hướng hay cấm rẽ. Khung nhận RESET vẫn phát 0, ghi `operator_reset` và không tính thoát cua. Lệnh gửi sớm bị hủy.

### Lùi tay riêng

Dừng chương trình tự lái bằng Ctrl+C. Kiểm tra hướng bánh khi kê xe chắc chắn trước lần đầu. Chỉ sử dụng khi bạn trực tiếp quan sát thấy khoảng phía sau trống. Lệnh này không có quan sát từ camera sau.

```bash
cd /home/jetson/Dekisugi
python3 camera_drive_r5.py --drive --reverse-once
```

Khi có thông báo, gõ `LUI` rồi Enter. Mỗi lần xác nhận bridge gửi lệnh −0,09 m/s, góc 0 trong khoảng 0,40 giây, sau đó gửi 0 và thoát. Không tự tiến lại. Ctrl+C để ngắt. Quãng lùi thực chưa đo. Ghi riêng `records/manual_reverse.log` để không làm thay đổi thư mục camera mới nhất.

### Ghi thêm dữ liệu

Khi chạy R5 có motor, nếu ROS cung cấp `/odom_raw`, các dòng `R5_ODOM` trong motor.log gồm thời gian hệ thống lúc nhận, x, y, qz, qw, lấy mẫu cách nhau ít nhất khoảng 95 ms. So với `packet_wall_s` trong decisions.jsonl. Dữ liệu này chỉ phục vụ kiểm tra sau lượt chạy. Gói có motor thể hiện lệnh ứng dụng ghi vào bridge, chưa xác nhận quãng đường hoặc tốc độ thực. Khi đóng gói log chọn thư mục `camera_only_*` có `armed=true` và revision của lượt vừa chạy.

## Cấu hình trần tốc độ 0,50 m/s

Bản này triển khai bộ nhận diện cửa chữ T, giữ hướng rẽ, optical flow và xác nhận lối ra của R5. `--speed` đặt trần lệnh ROS `linear.x`. Giá trị mặc định là 0,12 m/s, khoảng cấu hình là 0,05–0,50 m/s. Khi chọn trên 0,12 m/s, bộ điều khiển chỉ tăng tốc trên cung gần thẳng, bắt đầu lái ngay, có ít nhất sáu mẫu hai mép và đoạn trống ít nhất 60 cm trên cung được chọn lẫn cung gần góc lái sẽ phát. Cần ít nhất 0,40 giây đủ điều kiện liên tục, không thấy luật, miệng nhánh hoặc biển mới. Mức tăng lệnh là 0,35 m/s². Pha tiếp cận, rẽ, xác nhận lối ra và cảnh không đủ điều kiện chạy nhanh dùng trần 0,12 m/s hoặc dừng theo quyết định hình học. Khoảng cách giữa hai quyết định vượt 0,30 giây sẽ khởi động lại quá trình tăng tốc. Bộ kiểm tuổi ảnh và watchdog vẫn dùng mốc 0,55 giây.

Bridge nhận trần theo từng phiên R5. V4 gọi bridge với mặc định cũ 0,15 m/s. Trong chế độ so sánh, dùng cùng trần 0,12 m/s nếu muốn đánh giá riêng quyết định hình học. Ở 0,50 m/s, phép so sánh phản ánh cả khác biệt về giới hạn tốc độ. Log ghi trần yêu cầu ở `requested_speed_mps` và điều kiện chạy nhanh mỗi khung ở `perception.cruise_eligible` khi chọn trần trên 0,12 m/s. Các giá trị tốc độ là lệnh, chưa đo bằng encoder hoặc video trên xe.

Chạy đoạn thẳng riêng với động cơ tắt để xem mức lệnh và kiểm cơ chế hạ tốc khi đến giao lộ.

```bash
python3 camera_drive_r5.py --tee right --speed 0.50
```

Để thử chuyển động, bắt đầu bằng lệnh 0,08 m/s ở mục 5. Tăng dần trên đoạn thẳng trong lượt thử riêng sau khi đã kiểm chiều lái, mốc sàn và đo khoảng dừng thực tế. Lệnh có động cơ nhận trần `--speed 0.50` qua cùng giao diện. Sáu lượt chuyển từ đoạn thẳng tới chữ T sạch đã qua mô phỏng với trần 0,50 m/s. Động lực thực, trễ servo, độ bám sàn và các điểm ảnh bị nhòe cần kiểm trên xe.

Trên 85 ảnh lưu ở 092128, dùng chung ảnh và kênh B/G, khởi tạo lại mỗi ảnh ở 0,12 m/s, mặc định `--tee stop`, V4 có 30 đề xuất tiến và R5 có 19. Trên 35 ảnh của 064721, kết quả là 24 và 14. Ở riêng khung 496 của 064721, R5 chờ với `--tee stop`, chọn −0,45 rad trên cung 32 cm với trái và +0,45 rad trên cung 34 cm với phải. Ảnh lẻ không tái hiện được chuyển động quang học giữa các khung, nên các số này mô tả độ thận trọng trước hình học ảnh đã lưu.

## Cập nhật sau lượt 103438

Xem [đối chiếu log và ảnh 103438](r5_offline/reports/103438.md). Lượt kế tiếp dùng `r5_revision=2`. R5 có thể đọc lại mặt biển xiên và mở khóa chờ trước khi rẽ nếu nhận lại đúng biển ba lần liên tiếp. Xác nhận lại không hoàn lại quãng tiến tiếp cận đã sử dụng, không bỏ điều kiện kiểm cung và không mở lại lỗi đã khóa trong lúc rẽ. Trong log, `entry_reconfirmed` đánh dấu lúc mở lại điều kiện xét đường, `cruise_blockers` chỉ ra dấu hiệu ngăn tăng tốc.

## 1. Cài và xem đề xuất lái

Trong PowerShell, chuyển đến thư mục chứa gói cập nhật và gửi lên xe.

```powershell
scp .\JetRacer_R5.zip jetson@jetracer-2:/home/jetson/Dekisugi/
```

Trong Terminal của Jetson, tại dự án hiện dùng cho V4, giải nén với `-o` để cập nhật cầu nối ROS và các file R5. ZIP không mang cấu hình camera hoặc engine.

```bash
cd /home/jetson/Dekisugi
unzip -o JetRacer_R5.zip
python3 build_camera_v4.py --status
python3 r5_offline/test_preview_r5.py
python3 camera_drive_r5.py --compare-v4 --tee right --speed 0.08
```

Dòng đầu của chương trình thật cần hiện `Controller r5 | comparison clean | motor False`. Thử tại ngã ba có biên ngang và hai cửa mở, không cần đặt biển khi thử lựa chọn mặc định. Dùng Ctrl+C, đổi `--tee right` thành `--tee left` và chạy lại. Thử thêm một lượt với biển mũi tên ngược hướng mặc định. Để xem cả danh sách cung, thêm `--trace-arcs` khi so sánh. Cách này tăng chi phí tính toán và ghi log.

- `--tee stop` là mặc định. Khi cả hai nhánh cùng hợp lệ và chưa có hướng, xe chờ. Với một nhánh hợp lệ duy nhất, xe có thể theo nhánh đó.
- `--tee right` hay `--tee left` là sở thích tại ngã ba chưa có chỉ dẫn. Biển bắt buộc đã xác nhận được ưu tiên. Biển cấm loại nhánh tương ứng. Nếu thấy thêm vạch báo một nhánh mà chưa xác minh được khoảng trống, xe có thể chờ.
- Màn hình vẫn in ga dự kiến khi tắt động cơ. Hãy xem `motor False`, `armed=false` và `motor_packet=null`. Khi xe đứng yên, phần dự đoán từ lệnh có thể tiếp tục tăng còn góc ước lượng từ ảnh bằng 0. Dừng với `turn_motion_mismatch` khi đó là kết quả dự kiến. Khởi động lại giữa các phép thử độc lập.
- Nếu muốn thử cả quá trình mà vẫn tắt động cơ, di chuyển xe bằng tay theo đúng cung trên sàn, hướng theo lệnh, không nhấc xe hay che camera. Phép thử này chỉ kiểm tra diễn biến quyết định.

## 2. Vì sao thay bộ chọn cung và thời điểm trả lái

Log 092128 ghi 2.917 quyết định. Khi có biển phải, 106 trong 190 dòng có ga. 35 dòng có góc +0,15 rad, lớn nhất +0,30 rad. Dưới luật này có 84 dòng dừng, gồm 50 thiếu mép, 15 chưa chắc khi chỉ có một mép, 18 vướng vùng quét và 1 cung quá ngắn. Đó là lý do phần mềm ghi cho cung tham chiếu. Không thể suy ra 84 lần gặp ngã ba.

Từ khung 2642 đến 2669, `short_turn right` chuyển qua nhiều trạng thái rồi về `follow` sau 3,930 giây. Ở 2647, 2649, 2664 và 2666, bộ điều khiển đã cam kết rẽ nhưng lại chọn đoạn dẫn gần thẳng. Khung 2668 dừng do vùng quét. Đến 2669 luật biến mất và lệnh lái đổi sang trái nhẹ. Diễn biến khớp với thời hạn 3,8 giây nếu mất biển trên 0,9 giây trong `Junction.current()` của V4. Tích phân lệnh giữa các khung cho khoảng 33,9 cm và 12,89° theo mô hình đã cấu hình. Không có đo góc thân xe hoặc chuỗi ảnh đủ để xác nhận đường đi thật trong đoạn này.

Với chiều dài cơ sở 18 cm, mô hình xe đạp cho bán kính của tâm trục sau R = L / tan(|δ|). Khi δ bằng 0,15 / 0,30 / 0,45 rad thì R xấp xỉ 119 / 58 / 37 cm. Cua bán kính tâm 43 cm cần khoảng 0,396 rad. Nếu tốc độ thực đúng 0,12 m/s và góc lái tức thời đạt 0,45 rad liên tục, để đổi hướng 90° cần khoảng 4,88 giây. Những phép tính này giả định góc lệnh khớp góc bánh tương đương. Xem [mô hình động học](https://uk.mathworks.com/help/robotics/ug/mobile-robot-kinematics-equations.html).

## 3. R5 thay đổi gì

- Khi gặp biên ngang, tìm phần biên kéo tiếp về mỗi bên và một khoảng nối nhìn được từ làn hiện tại. Cần xác nhận liên tiếp. Đường đối diện có thể đóng. Với ngã tư có biển, tìm góc xa của nhánh được yêu cầu. Nếu chỉ thấy biển ở xa hoặc vạch ngang trước giao lộ, chỉ tiến có giới hạn khi vẫn có cặp mép và cung tiến hợp lệ.
- Dò riêng chuỗi ít nhất 6 vạch trắng ngang ở cửa bên trước khi phép đóng hình thái nối chúng lại. Bộ lọc chỉ thay đổi vùng cục bộ quanh vạch tại một ngã ba tiềm năng hoặc khi rẽ theo hướng đã chọn. Nó giữ các vùng màu cam đậm. Vạch mờ, ánh hồng, phản quang và bóng đổ vẫn có thể làm mất hoặc thêm biên.
- Khi đã bắt đầu `turning`, giữ hướng ngay cả nếu biển biến mất. Chấm cung đánh lái ngay theo bán kính cần thiết, trong giới hạn cũ. Không chèn lại đoạn thẳng 9 hoặc 18 cm. Mỗi khung phải có cung đủ bằng chứng. Hết cung thì dừng, giữ hướng chờ quan sát mới. Bộ điều khiển tiếp tục bám làn V4 trên đoạn thường.
- Theo dõi các điểm trên mặt sàn giữa hai ảnh, chiếu xuống mặt đất và ước lượng chuyển động bằng RANSAC. Dự đoán từ lệnh chỉ giúp bác bỏ kết quả không hợp lý. Đến gần hướng mới, `verify_exit` cho phép chỉnh lái nhỏ. Để báo `exit_confirmed` cần góc từ ảnh ≥ 74°, góc mô hình ≥ 64°, làn ra ổn định ít nhất 4 khung, tiến thêm ≥ 6,5 cm khi kiểm tra lối ra và dịch ngang ước lượng đủ để đuôi xe qua biên làn cũ. Việc ước lượng vị trí đuôi dùng giả thiết trục sau bắt đầu gần tim làn, phần nhô sau 3,5 cm. Hãy kiểm bằng video ngoài xe.
- Khi dừng do mất cung, không có thói quen trả về `follow` chỉ vì quá giờ. Sai chuyển động lớn, ngược chiều, ảnh bị gián đoạn khi rẽ hoặc vượt thời hạn kiểm chứng sẽ khóa ga. Xem mục RESET ở trên để biết trường hợp nào có thể bắt đầu lại trong cùng phiên. Bộ chuyển tiếp ROS còn giới hạn tuổi lệnh 0,55 giây. R5 giới hạn lệnh trong cua ở 0,12 m/s.
- R5 xử lý pha rẽ gần 90° khi có mũi tên hoặc có miệng chữ T được xác nhận. Chọn đường tránh theo biển cấm ở giao lộ mở khác vẫn dùng quy tắc V4. Chưa triển khai bản đồ các giao lộ liên tiếp. Không coi một biển ở đường bên là hướng đúng nếu chưa đối chiếu ảnh.

## 4. Đọc lỗi ngay trên xe

| Trạng thái hoặc trường | Cần kiểm tra |
|---|---|
| `tee_confirm`, `tee_choose_route` | Xem `arms`, −1 là trái và +1 là phải. Khi thấy cả hai nhánh và thiếu biển, đặt lựa chọn thử |
| `tee_no_opening`, `tee_wrong_side` | Đối chiếu `side_bars`, biên ngang, ảnh gốc và ảnh mask. Có thể bị lấp cửa hoặc gán nhầm biển |
| `tee_too_close` | Biên ngang gần hơn diện tích cần để cua theo ước lượng. Thử bắt đầu sớm hơn và đo lại bán kính |
| `align_mouth`, `approach_branch` | Đang tiến đến vị trí bắt đầu cua. Thử xác nhận lệnh chuyển sang `turning` trước khi mũi xe sát viền đối diện |
| `turn_no_checked_arc`, `one_edge_uncertain` | Trong `perception.turn.checks` xem `n_sweep`, `n_supported`, `n_checked`. Xem thêm `perception.arcs` khi bật ghi mọi cung. `best_clear` có thể thuộc cung dẫn thẳng |
| `turn_prohibited` | Có biển cấm liên quan hướng đang giữ. Bộ điều khiển giữ dừng |
| `turn_motion_mismatch` | So sánh `visual_deg`, `predicted_deg`, `inliers` và `flow_count`. Kiểm tra sàn ít chi tiết, rung, trượt, ga yếu, sai góc và phép chiếu |
| `entry_unverified`, `turn_sign_conflict` | Xem `entry_phase`, `recheck_votes` và các hộp biển. Trước khi bắt đầu rẽ, có thể xác nhận lại đúng biển |
| `turn_frame_gap`, `entry_frame_gap`, `turn_stale` | Xem tuổi ảnh và thời gian giữa các quyết định. Thử chỉ R5, động cơ tắt, để tách chi phí so sánh |
| `exit_not_visible`, `turn_unverified` | Chưa đủ bằng chứng để về làn mới. Kiểm tra hai mép làn ra, góc camera và quãng dịch ngang |
| `exit_confirmed` | Phần mềm đã chấp nhận lối ra. So với video quay từ trên để xác nhận đuôi đã qua và xe đi trong làn mới |

Kết thúc bằng Ctrl+C. Trong chính thư mục dự án, lấy đúng đường dẫn mà chương trình in sau “Ghi log”. Nếu lượt R5 vừa kết thúc là lượt mới nhất, có thể dùng các lệnh sau.

```bash
cd /home/jetson/Dekisugi
run=$(ls -td records/camera_only_*/ | head -n 1)
python3 r5_offline/review_run_r5.py "$run"
python3 -m zipfile -c "${run%/}.zip" "${run%/}"
```

Giữ lại `decisions.jsonl`, `camera_ground.json`, `grid.png` nếu có, ảnh và mask trước, trong và sau mỗi cua. `shadow_clean` là V4 cùng khung. Ảnh mốc lấy ở chế độ so sánh. R5 cấp lại ngân sách ảnh mỗi cua. Hàng đợi ghi đầy vẫn có thể bỏ ảnh.

## 5. Đo trước khi chạy có ga

1. Cố định camera và đặt các điểm sàn theo `r5_offline/moc_san_r5.csv`. Gốc tọa độ là tâm trục sau, x dương sang phải, y dương hướng trước. Điền pixel ảnh gốc 640 × 480 vào bản sao CSV, giữ riêng các hàng test. Điểm khuất thì để trống cả u và v. Thu ít nhất 6 điểm fit và 3 điểm test trải rộng, kể cả hai bên. Dùng `grid.png` khi xe đứng nguyên vị trí. Cờ `--camera-checked` chỉ là xác nhận thủ công.
2. Dùng lệnh dưới với CSV đã điền. Script kiểm tra cấu hình thật của xe và thử khớp lại. Tùy chọn `--new` chỉ tạo một tệp ứng viên mới khi đủ mốc, sai số p95 fit và test không quá 2 cm và p95 test không xấu thêm quá 0,05 cm. Đây là ngưỡng thử nghiệm đề xuất. Chỉ chạy dòng xem ứng viên khi tệp mới đã được tạo. Kiểm tra lại ở vị trí khác. Cấu hình hiện tại trên xe vẫn được giữ.

```bash
python3 r5_offline/check_ground_r5.py moc_san_da_do.csv --new ground_candidate_r5.json
python3 camera_drive_r5.py --calibration ground_candidate_r5.json --compare-v4 --tee right --speed 0.08
```

3. Kiểm tra dấu lái và góc bánh bằng quy trình điều khiển tay quen dùng trên sa bàn trống. Với từng hướng, ghi vết tâm trục sau khi giữ một góc không đổi. Đo bán kính trái và phải, đo quãng đường thực trong một khoảng thời gian. Nếu tính từ dây cung dài c và độ võng h thì R = c²/(8h) + h/2. Góc bánh tương đương là atan(L/R). Cần kiểm tra cách node trên xe diễn giải `angular.z`. Dấu khi gửi ROS được đảo so với góc nội bộ theo mã cũ. Không tăng giới hạn chỉ vì bánh chưa quay đủ.
4. Nếu xe có thể qua bằng một cung, ưu tiên vào đúng điểm. Nếu bán kính thực quá lớn, xét lại quỹ đạo đưa xe về mép đối diện trong phạm vi làn. Chỉ cân nhắc lùi khi luật cho phép, đã xác nhận vùng phía sau trống, bridge hỗ trợ số lùi và đo được khoảng lùi. Bộ điều khiển tự động vẫn chặn lùi.
5. Sau khi kiểm tra mốc, cơ cấu lái, vùng thử trống và cách ngắt nguồn, mới thử từng lượt ngắn có giám sát. Dùng đúng cấu hình đã kiểm tra. Nếu đã chọn tệp ứng viên, thêm cùng tham số `--calibration ground_candidate_r5.json`. Lệnh dưới sẽ cấp quyền điều khiển động cơ.

```bash
python3 camera_drive_r5.py --drive --camera-checked --tee right --speed 0.08
```

Thử từng ca riêng từ giữa làn, sau đó lệch khoảng 4 cm theo cả hai phía. Thử chữ T trái, chữ T phải, ngã tư có mũi tên bị khuất khi vào cua, biển cấm, đường cụt và cua chữ U. Quay video ngoài xe. Ghi ca qua khi xe chọn đúng nhánh, toàn bộ thân qua cửa và xe đi ổn định thêm ít nhất 0,5 m trong làn mới, không cần người đẩy. Dừng phép thử khi có nguy cơ chạm biên. Không dùng số khung có ga làm số cua thành công.

## 6. Đối chứng ngoại tuyến

Các lệnh sau cần Python 3, NumPy và OpenCV. Có thể chạy từ thư mục giải nén trên PC. Dùng `python` thay `python3` nếu môi trường Windows dùng tên đó.

```bash
python3 r5_offline/test_preview_r5.py
python3 r5_offline/test_turn_r5.py --full
python3 r5_offline/test_u_r5.py
```

Với dữ liệu gốc đã tải từ Drive, thay đường dẫn bằng đường dẫn thật.

```bash
python3 r5_offline/check_commands.py chi_so_092128.csv
python3 r5_offline/review_saved.py camera_only_20261220T064721362378Z --tee right
```

Đã chạy trên PC Python 3.12, OpenCV 4.11 và NumPy 2.3.5. Tệp `reference_ground.json` chỉ dùng cho kiểm thử. Các báo cáo ở `r5_offline/reports`.

| Phép thử | Kết quả |
|---|---|
| Chữ T có chỉ dẫn, xuất phát giữa làn | V4 qua 13/14, R5 qua 14/14 |
| Ngã tư có chỉ dẫn rẽ, xuất phát giữa làn | V4 qua 2/14, R5 qua 14/14 |
| R5 lệch tâm ban đầu ±4 cm | 16/16 |
| R5 không biển và có chọn hướng tại T | 2/2 |
| R5, 0,08 m/s, hai hướng tại T và ngã tư | 4/4 |
| R5, sàn đồng màu trong mô phỏng | 4/4 dừng vì chuyển động ảnh không phù hợp. Không hoàn tất cua |
| Chữ U sạch | Qua cả hai chiều. Lệch tim lớn nhất khoảng 9,5 và 10 cm |
| 35 ảnh rời lượt 064721 ở chế độ mặc định | V4 đề xuất tiến 24 ảnh, R5 14 ảnh. R5 dừng thêm 10 ảnh |
| Ảnh 496 lượt 064721 | Dò được hai nhánh. Mặc định chờ hướng. Với tùy chọn trái hoặc phải, đề xuất −0,45 rad trên cung trống 32 cm hoặc +0,45 rad trên cung trống 34 cm |

Mô phỏng dùng làn 60 cm, chiều dài cơ sở 18 cm, biên sạch, sàn phẳng, phép chiếu lý tưởng, bước 0,2 giây, không trễ servo hay trượt. Đưa luật biển đã xác nhận vào bộ điều khiển rồi cho biển mất. Các độ sâu đến tim đường ngang là 38, 43, 48, 52, 57, 60 và 67 cm. Tiêu chí chung là tâm trục sau đi ngang hơn 74 cm theo hướng cần rẽ, lệch tâm làn ra dưới 15 cm, sai hướng dưới 18° và các điểm thân lấy mẫu nằm trong đường. R5 còn phải báo xác nhận lối ra. Các ca được dùng để phát triển thuật toán. Đây chưa phải đánh giá độc lập trên đường thi.

Khi kiểm tra ảnh rời, khởi tạo lại lịch sử cho từng ảnh, dùng mask B/G đã lưu và luật biển từ log. Khi cần xác nhận hình học lần hai, đưa lại cùng ảnh. Ảnh 496 không có luật biển được ghi nhận. Cung trống chỉ là phần đầu nhìn được, có thể bị chặn ở phần sau. Chưa có chuỗi ảnh gốc liên tục của 092128 để phát lại chuyển động camera. Phải kiểm chứng trên xe trước khi xem đây là bản thay thế.
