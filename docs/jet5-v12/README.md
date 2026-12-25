# Jet5 V12: rẽ rộng hơn, theo biển cấm, tự lùi có đánh lái

Viết ngày 25/12/2026. **Chưa chép lên xe, chưa chạy động cơ.** V10 và V11 không đổi byte nào. V12 giữ phần chạy giữa đường và dừng đèn đỏ của V11 ([hướng dẫn V11](../jet5-v11/README.md)).

## Vì sao V11 chạm vạch

Tính từ ảnh và log của 10 lượt V11 (`records (8).zip`). Camera không thấy bánh xe, nên đây là kết quả tính, không phải nhìn thấy.

- **V11 đánh lái sớm khoảng 20 cm.** Trục sau còn cách mép góc 36–45 cm thì xe đã vào cung; đúng ra là khoảng 20–26 cm.
- Lúc log dừng, bánh trước phía trong đã lấn khoảng 4 cm (201958), 2 cm (201926) và 5–6 cm (202121). Nếu rẽ hết thì phía trong lấn 8–14 cm. Sai số khoảng ±2–3 cm.
- Bánh sau cũng cắt vào trong, nhưng chỉ đánh lái ra ngoài mà không vào cua muộn hơn thì không đủ.
- Tôi tin chắc vào hướng kết luận (vào cua quá sớm), không chắc vào từng cm.
- **Chưa khớp:** lượt 201811 đã rẽ xong trên xe, trong khi mô phỏng nói V11 lần nào cũng chạm. Log không cho biết lượt đó có chạm hay không.

## Đã sửa gì

| Lỗi | V12 làm gì | Công tắc trong `runtime/jet5_v12.json` |
|---|---|---|
| Nhảy sang góc đảo xa (201849, 201926, 202226) | Khóa góc gần nhất, đo bằng mét trên mặt sàn. Khi góc khuất thì dùng góc đảo đối diện, rồi trí nhớ tối đa 0,50 m hoặc 7 s | `corner_lock_enabled` |
| Vào cua sớm | Chờ tới điểm tính được rồi mới đánh hết lái | `late_turn_enabled` |
| Cua hẹp (nét vàng) | Lệch ra ngoài 4 cm ở đường 400 mm, 8 cm ở đường 600 mm trước khi vào cua. Mất thấy góc lúc này không làm xe dừng ngay | `wide_enabled` |
| Gặp góc mà không đủ chỗ (nét xanh) | Tự dừng, lùi với lái ngược, rồi đánh lái vào làn mới. Không cần bấm gì | `reverse_enabled` |
| Biển cấm đi thẳng (202201) | Rẽ phải trước biển; chỉ rẽ trái khi chỉ có lối trái. Không xác nhận được lối rẽ thì dừng trước biển, lý do `no_entry_no_turn` | `no_entry_enabled` |
| Kẹt chờ mép ngang ở ngã tư (202036) | Không còn dùng điều kiện đó khi đã khóa góc | `corner_lock_enabled` |
| Đang tới đèn đỏ mà mất đọc đèn | Đỏ đã đọc từ 5 khung và vạch qua đường gần thì vẫn dừng, chờ xanh | `red_lost_hold_enabled` |
| Khối đỏ cạnh đường ngoài | Không coi là đèn đỏ | `outer_red_filter_enabled` |

Dòng về đèn là lỗi tôi gặp khi phát lại lượt 201958: mất đọc đèn vài khung thì V11 quay về "không có đèn" và có thể chạy tiếp. Trên xe lượt đó vẫn dừng đúng.

### Khoảng cách tới góc đảo

`min_clearance_m` là mức tối thiểu, mặc định 2 cm. **Không thể giữ xa hơn nhiều trên đường 400 mm:** xe rộng 18 cm và bán kính quay khoảng 44 cm, nên tốt nhất theo hình học chỉ khoảng 5 cm. Từ đường ngoài 600 mm được khoảng 8 cm. Đặt `min_clearance_m` lớn hơn các số này chỉ làm xe lùi hoặc dừng nhiều hơn.

### Tự lùi

- Ga lùi 0,10, mỗi nhịp tối đa 0,25 m hoặc 2 s, tối đa 2 nhịp mỗi lần rẽ. Có nghỉ 0,8 s ở số 0 trước và sau khi lùi.
- Hết nhịp, không nhúc nhích hoặc quay sai chiều thì dừng và ghi lý do. STOP luôn thắng. Đang chờ đèn đỏ thì không lùi.
- **Phía sau không được kiểm tra.** Camera chỉ nhìn trước, và notebook này không đọc LiDAR. Phải có người nhìn phía sau xe.
- Quãng lùi là ước lượng từ 13 nhịp lùi thẳng của V10 (khoảng 0,195 m/s, sai số khoảng 20%). **Xe chưa từng lùi khi đang đánh lái.**

## Kết quả

### Đã xác minh trên xe

Chưa có gì cho V12.

### Kiểm thử giả lập: hình học, 500 ca mỗi kiểu

Vị trí, hướng, tốc độ và bán kính quay được lấy ngẫu nhiên quanh số đo. Rẽ trái và rẽ phải đối xứng nên dùng chung một kết quả. Mô hình do tôi dựng, nên tỉ lệ này không phải tỉ lệ trên xe.

| Kiểu rẽ | V11 chạm | Chỉ lấy rộng | Lấy rộng + lùi | Khoảng hở bánh giữa: V11 → V12 |
|---|---|---|---|---|
| Đường 400 vào nhánh 400 | 500 | 24 | 23 | −10,4 → +3,1 cm |
| Vòng ngoài 600 vào nhánh 400 | 499 | 1 | 1 | −7,6 → +6,8 cm |
| Nhánh 400 ra vòng ngoài | 500 | 17 | 16 | −10,4 → +5,4 cm |
| Như dòng 1, thấy góc quá muộn | – | 477 | 0 | (chỉ rộng) −9,7 → (có lùi) +6,2 cm |
| Như dòng 2, thấy góc quá muộn | – | 477 | 0 | −9,3 → +7,4 cm |
| Như dòng 3, thấy góc quá muộn | – | 14 | 0 | +6,2 → +6,7 cm |

Khi vào cua bình thường thì không cần lùi. Lùi chỉ có ích khi thấy góc quá muộn; lúc đó thân xe (không phải bánh) vẫn nhô qua vạch ở 8–32 ca trên 500. Số liệu: [mo-phong-re.csv](mo-phong-re.csv).

### Kiểm thử giả lập: mã thật chạy trên ảnh dựng

Mã V12 tự lái một xe mô phỏng trên ảnh dựng, 15 lượt ngẫu nhiên: 13 lượt rẽ xong, bánh không chạm (hở 3,4–9,4 cm). Hai lượt hỏng, đều là đặt xe quá sát góc ngay từ đầu:

- Một lượt không nhận ra góc và **chạy thẳng qua lối rẽ, không dừng**.
- Một lượt tự dừng vì vùng đỏ.

Vì vậy hãy đặt xe cách góc ít nhất 60 cm.

### Phát lại 10 lượt V11

Video do V11 lái. Phát lại chỉ cho biết V12 chọn góc nào và lúc nào, **không chứng minh đường đi mới**.

| Lượt | V12 quyết định |
|---|---|
| 201849 | Khóa đúng góc phải, vào cua giây 10,8, dự kiến hở 8 cm. V11 không rẽ |
| 202036 | Dừng đèn đỏ như cũ, rẽ trái giây 18,8, dự kiến hở 3 cm |
| 202201 | Nhận biển cấm giây 0,6, rẽ phải giây 7,4 trước biển, dự kiến hở 5 cm. Video hết đường rẽ thật nên cuối lượt báo `turn_unverified` |
| 202226 | Rẽ trái giây 14,3, dự kiến hở 8 cm |
| 201958 | Dừng đèn đỏ giây 8,9 đến 19,5 rồi đi. Lúc V11 đánh lái (22,8) thì V12 còn chờ |
| 201811, 201926, 202121 | Lúc V11 đánh lái thì V12 còn chờ. Sau đó video không còn so được |
| 201910, 202105 | Chỉ chạy đường thẳng |

Số liệu: [phat-lai-10-luot.csv](phat-lai-10-luot.csv).

**Biển cấm trên 592 ảnh thật đã gán nhãn:** đọc được 8/8 biển hướng về xe và không nhầm lần nào trên 556 ảnh không có biển cấm. Biển xoay nghiêng nhiều thì phần lớn bị bỏ qua (đọc 1/14); 14 biển còn xa hoặc bị cắt ở mép ảnh thì không đọc được. Tôi giữ vậy vì biển đó thường dành cho đường khác, nhưng nếu BTC đặt biển nghiêng về phía xe thì V12 có thể không thấy.

### Test

Trên mã cuối: 98 test V12 đạt (38 test hành vi, 60 test an toàn notebook), 84 test V11 và 151 test V10 vẫn đạt.

### Chưa xác minh

- Mọi đường đi thật của V12 và khoảng hở thật.
- Lùi khi đang đánh lái, và ESC đổi chiều trong lúc AUTO.
- Tốc độ xử lý trên Jetson. Trên laptop, trung vị khoảng 4–5 ms mỗi khung, gần bằng V11 (3–5 ms).
- Thông số ống kính lấy từ 11 khung hình của ba lượt, chỉ đúng với vị trí camera hiện tại. **Đừng chỉnh giá camera.**

## Chép lên xe

Chạy từng lệnh trong PowerShell. Lệnh tạo thư mục riêng `live-v12`, dừng nếu thư mục đã có, không động tới `live-v10` và `live-v11`.

```powershell
Set-Location 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26'
```

```powershell
$car = 'jetson@jetracer-5'
```

```powershell
scp .local\live-inference-jet5-signs12.zip "${car}:~/"
```

```powershell
if ($LASTEXITCODE -eq 0) { ssh $car 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/live-v12 && cd ~/Dekisugi/live-v12 && python3 -m zipfile -e ~/live-inference-jet5-signs12.zip . && sha256sum --quiet -c SHA256SUMS && echo OK' }
```

Phải thấy `OK`. Tắt kernel cũ, mở `Dekisugi/live-v12/live_inference.ipynb`, chạy từ đầu và kiểm tra tên `LIVE_JET5_SIGNS_12`.

**Quay về bản cũ:** STOP, Shutdown Kernel, mở lại notebook trong `live-v11` hoặc `live-v10`.

## Thứ tự thử

Luôn có người giữ STOP. Bật tuân theo biển báo và để Auto max ít nhất 0,10. Sửa công tắc thì phải khởi động lại kernel.

1. **Kê bánh khỏi sàn, `reverse_enabled` = true.** Bấm nút lùi cũ của notebook để kiểm tra bánh quay lùi. Sau đó cầm xe đặt sát góc, có biển rẽ trước mặt, cho AUTO rồi xoay tay chậm theo hướng rẽ khoảng 50° để xe tự quyết định lùi.
   Đạt: bánh dừng hẳn trước khi đổi chiều, quay lùi thật, lái ngược với hướng rẽ, STOP cắt ngay, FPS từ 15 trở lên. Vì xe không tự di chuyển nên việc dừng với `reverse_no_motion` hoặc `turn_unverified` ở bước này là bình thường. Nếu cầm tay không gây được nhịp lùi thì ghi lại là chưa kiểm được, không coi là đạt.
2. **Chạy đất, `reverse_enabled` = false.** Mỗi kiểu rẽ ba lượt, đặt xe cách góc ít nhất 60 cm. Quay video từ ngoài, thấy rõ bánh phía trong.
   Đạt: bánh không chạm vạch. Ở bước này xe vào cua muộn có thể cắt góc vì chưa được lùi.
3. **Biển cấm**, ba lượt. Đạt: rẽ phải trước biển.
4. **Bật lại `reverse_enabled`.** Lặp lại bước 2, rồi thử một lượt đặt xe gần góc. Phía sau trống ít nhất 50 cm.
5. **Đèn đỏ** rồi cả vòng.

Ghi mỗi lượt vào `docs/smartcity-nhat-ky-chay.md`, kèm bánh nào chạm nếu có.

Log mới: `corner_z_m`, `corner_source`, `pose_x_m`, `pose_y_m`, `turn_psi_deg`, `turn_clearance_m`, `wide_shift_m`, `reverse_count`, `gear`, `v12_event` (lý do lùi, góc lái, quãng lùi, hướng xe, khoảng hở dự kiến).
