# Jet5 V13: có biển quẹo thì tìm cho ra lối quẹo

> **KHÔNG DÙNG V13: gặp biển cấm là lỗi.** Mã báo `ValueError` ở mọi ảnh có biển cấm, notebook ghi `inference_error` và xe dừng hẳn. Dùng [V13.1](../jet5-v13-1/README.md) hoặc quay lại V12 (`live-v12`).

Viết ngày 25/12/2026. **Chưa chép lên xe, chưa chạy động cơ.** V10, V11, V12 không đổi byte nào. V13 là V12 cộng đúng một việc: khi có biển rẽ (hoặc biển cấm đi thẳng) mà chưa thấy lối, xe tự lùi hoặc nhích tới để tìm thay vì dừng hay chạy qua.

## Vì sao V12 không tìm thấy lối

Tính từ log và ảnh của 9 lượt V12 (`records (9).zip`).

| Lượt | Chuyện gì xảy ra | Chỗ trong mã V12 | V13 làm gì |
|---|---|---|---|
| 212728, 213139 | Không đo được bề rộng đường nên coi đường ngoài 600 mm là 400 mm. Xe tưởng mình ngoài đường, vào cua sớm khoảng 25 cm rồi dừng `turn_no_room` | `_place`, `runtime/jet5_guide_v12.py:225` | Góc cách xe trên 34,5 cm theo chiều ngang thì chắc chắn là đường 600 mm |
| 213149 | Góc gần đã ra khỏi khung hình từ đầu. Góc đối diện thấy rất rõ ở 77 cm nhưng V12 chỉ nhận tới 62 cm, nên xe chạy thẳng qua | `runtime/jet5_corner_v12.py:212` | Nhận góc đối diện tới 90 cm và suy ra lối rẽ từ đó |
| 212638, 213058 | Vừa rẽ trái xong gặp ngay biển phải. Xe còn lệch 8–10° nhưng V12 coi là thẳng, tính sai chỗ đứng rồi dừng `turn_no_room` | `_psi`, `runtime/jet5_guide_v12.py:234` | Đo hướng xe theo vạch của đảo đối diện |
| 212547 | Đang quay thật nhưng mảng tường trơn không đủ điểm để đo, dừng `turn_unverified` | `_drive_turn`, `runtime/jet5_guide_v12.py` | Đo bằng điểm mờ hơn. Vẫn không được thì ước lượng tối đa 1,2 s |

## Khi vẫn chưa thấy lối

1. Đọc được biển thì xe nhớ biển cho tới khi đi tới chỗ biển. V12 quên sau 3 giây.
2. Tới gần biển mà chưa khóa được góc, hoặc V12 định dừng vì mất góc hay thiếu chỗ: xe nghỉ 0,8 s, **lùi tối đa 30 cm** rồi nhìn lại. Nếu đang cua dở thì lùi theo đúng cung vừa đi.
3. Vẫn chưa thấy: nhích tới tối đa 20 cm, lần đầu đánh lái về phía biển để camera nhìn sang bên đó.
4. Thấy lối thì quay lại cách rẽ của V12.
5. Hết 3 lần tìm mà không thấy thì dừng, lý do `opening_not_found`.

Giới hạn an toàn:

- Chỉ lùi trong quãng xe vừa chạy tới, ước lượng theo thời gian vì xe không đọc encoder ở đây.
- **Phía sau không có cảm biến nào kiểm tra.** Phải có người nhìn sau xe.
- STOP luôn thắng. Đèn đỏ thì đứng yên, không tìm và không lùi. Mất hình quá 0,3 s thì dừng.
- Với biển cấm, xe không nhích tới khi còn cách biển dưới 30 cm.

Tham số ở `runtime/jet5_v13.json`. Đặt `search_enabled` = `false` thì mọi quyết định giống V12. Sửa xong phải khởi động lại kernel.

## Kết quả

### Đã xác minh trên xe

Chưa có gì cho V13. **V12 cũng chưa từng tự lùi trên xe** (`reverse_count` bằng 0 ở cả 9 lượt), nên nhịp lùi trong AUTO là phần mới hoàn toàn với xe thật.

### Kiểm thử giả lập: mã thật chạy trên ảnh dựng

8 lượt ngẫu nhiên mỗi kiểu, dùng bộ số chưa từng dùng lúc chỉnh mã. Tỉ lệ này không phải tỉ lệ trên xe.

| Kiểu | V12 rẽ xong | V13 rẽ xong | V13 hở ít nhất |
|---|---|---|---|
| Vào cua bình thường | 8/8 | 8/8 | 0,4 cm |
| Xuất phát khi góc gần đã ra khỏi khung | 8/8 | 8/8 | 3,9 cm |
| Đọc biển muộn, góc đã ngang xe | 3/8 | 8/8 | 4,8 cm |
| Vừa rẽ xong gặp biển, xe còn lệch | 1/8 | 8/8 | 3,8 cm |
| Vạch chỉ hiện khi đã sát góc | 4/8 | 8/8 | 1,6 cm |
| Đường ngoài, không đo được bề rộng | 0/8 | 8/8 | 3,6 cm |

Tổng: V12 24/48, V13 48/48, V13 không lần nào bánh chạm vạch. V12 chạm 2 lần. V13 lùi nhiều nhất 32 cm, tính cả quãng trôi. Trong lúc chỉnh, có ca chỉ hở 1–2 cm, nhỏ hơn sai số của mô hình, nên trên xe vẫn có thể chạm. Số liệu: [mo-phong-tim-duong.csv](mo-phong-tim-duong.csv).

### Phát lại 9 lượt V12

Video do V12 lái, nên chỉ cho biết V13 quyết định gì, **không chứng minh đường đi mới**.

- 213200, 213532 (hai lượt tốt): khóa góc, giữ đèn đỏ và vào cua cùng lúc với V12. Cuối 213532 bản phát lại báo `turn_unverified`; V12 phát lại cũng vậy, còn trên xe thì không.
- 212728, 213139: không vào cua sớm và không dừng nữa, tiếp tục tiến tới góc. Video hết trước chỗ rẽ thật.
- 213149: khóa lối ở giây 0,7, vào cua giây 2,4, dự kiến hở 5 cm.
- 212547: rẽ trái như V12, video không cho thấy phần sau.
- 212638, 213058: lần rẽ trái như V12. Video hết ngay khi đọc xong biển phải. Khi cho lệnh rẽ phải sớm hơn khoảng 1 giây, V13 khóa được lối nhưng khoảng hở dự kiến chỉ **0,8–0,9 cm**, tức là rất sát.

### Test

98 test V13 đạt (36 hành vi, 62 an toàn notebook). 98 test V12, 84 test V11 và 151 test V10 vẫn đạt.

### Chưa xác minh

- Mọi đường đi thật của V13, quãng lùi thật và ESC đổi chiều trong AUTO.
- Tốc độ xử lý của V13 trên Jetson.
- Biển đặt ở nơi thật sự không có lối: xe sẽ tìm 3 lần rồi dừng.

## Chép lên xe

Chạy từng lệnh trong PowerShell. Lệnh tạo thư mục riêng `live-v13`, dừng nếu thư mục đã có, không động tới `live-v12`.

```powershell
Set-Location 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26'
```

```powershell
$car = 'jetson@jetracer-5'
```

```powershell
scp .local\live-inference-jet5-signs13.zip "${car}:~/"
```

```powershell
if ($LASTEXITCODE -eq 0) { ssh $car 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/live-v13 && cd ~/Dekisugi/live-v13 && python3 -m zipfile -e ~/live-inference-jet5-signs13.zip . && sha256sum --quiet -c SHA256SUMS && echo OK' }
```

Phải thấy `OK`. Tắt kernel cũ, mở `Dekisugi/live-v13/live_inference.ipynb`, chạy từ đầu và kiểm tra tên `LIVE_JET5_SIGNS_13`.

**Quay về V12:** STOP, Shutdown Kernel, mở lại notebook trong `live-v12`. Bản dự phòng trên laptop: `.local/backup-v12-chay-tot-20261225/`.

## Thứ tự thử

Luôn có người giữ STOP và nhìn phía sau xe. Bật tuân theo biển báo, Auto max ít nhất 0,10.

1. **Kê bánh khỏi sàn.** Cho camera thấy biển rẽ rồi che vạch mặt đường. Đạt: bánh dừng hẳn, quay lùi, dừng, quay tới; STOP cắt ngay.
2. **Rẽ bình thường**, một lượt mỗi bên, đặt xe cách góc ít nhất 60 cm. Đạt: chạy như V12.
3. **Đặt xe ngang lối rẽ** như lượt 213149, phía sau trống ít nhất 50 cm.
4. **Rẽ trái rồi gặp ngay biển phải** như 213058. Quay video bánh phía trong vì ca này sát nhất.
5. Đường ngoài như 212728, rồi cả vòng có đèn đỏ.

Log mới: `look_mode`, `look_why` (vì sao phải tìm), `look_count`, `look_moved_m`, `sign_z_m`, `found_by`.
