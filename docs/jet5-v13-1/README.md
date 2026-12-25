# Jet5 V13.1: V13 đã sửa lỗi gặp biển cấm

Viết ngày 25/12/2026. **Chưa chép lên xe, chưa chạy động cơ.** V10 đến V13 không đổi mã. V13.1 dùng lại nguyên cách tìm lối quẹo và mọi ngưỡng của V13 ([mô tả](../jet5-v13/README.md)).

## Lỗi đã sửa

Khi thấy biển cấm, V12 theo dõi cùng lúc góc phải và góc trái. V13 đổi khoảng tìm góc từ 2 giá trị thành 3, nhưng phần theo dõi góc trái vẫn là mã V12 chỉ nhận 2 giá trị. Mã báo `ValueError` ở ảnh kế tiếp, notebook ghi `inference_error` và xe dừng hẳn. Lỗi xảy ra với **mọi** biển cấm.

Còn một lỗi thứ hai nằm sau lỗi đó: V13 xác nhận góc phải chậm hơn V12 vài ảnh, nên ở ngã tư góc trái có thể được chọn trước và xe **rẽ trái thay vì rẽ phải**. Trước khi sửa, 12/30 chỗ xuất phát thử bị rẽ nhầm.

Sửa trong `runtime/jet5_guide_v13_1.py`:

- Phần theo dõi góc trái nhận đúng 2 giá trị như V12.
- Khi chỉ có lối trái và xe chọn lối đó, phần theo dõi này có đủ dữ liệu mà cách rẽ của V13 cần. Trước đây chỗ này cũng sẽ lỗi.
- Góc trái chỉ được chọn khi không thấy gì ở bên phải.
- Sau khi xe lùi hoặc nhích để tìm lối, vị trí góc trái cũ bị xóa vì không còn đúng.

## Kết quả

### Đã xác minh trên xe

Chưa có gì cho V13.1. V12 là bản duy nhất trong nhóm này đã chạy tốt trên xe. **Chưa bản nào từng tự lùi trên xe.**

### Kiểm thử giả lập

Các test mới không cấp sẵn lệnh rẽ: biển nằm trong ảnh và chính mã trên xe phải đọc ra.

- Ảnh thật của lượt 202201: V13 báo lỗi, V13.1 đọc biển cấm và ra lệnh rẽ phải. Đã thử cả qua notebook, AUTO không bị ngắt.
- Biển rẽ phải, rẽ trái, đi thẳng, biển cấm, lúc thấy rõ góc và lúc góc đã khuất: đều đi đúng, bánh không chạm vạch.
- Biển cấm ở ngã tư có cả hai lối, 30 chỗ xuất phát cách góc 40–105 cm: V13.1 chọn bên phải 30/30, V12 29/30. Chỉ có lối trái: V13.1 giống V12 ở cả 30 chỗ.
- Đèn đỏ, chờ, đèn xanh, rồi rẽ theo biển phải hoặc biển cấm: đúng.
- 48 ca tìm lối của V13 chạy lại bằng V13.1: rẽ xong 48/48, không ca nào chạm vạch.
- Tường trơn không đo được góc quay: V12 dừng `turn_unverified`, V13.1 rẽ tiếp nhưng có thể thẳng lái sớm (khoảng 65° thay vì 85°).
- Phát lại 19 lượt ghi trên xe (10 lượt V11, 9 lượt V12): V13.1 không có lỗi chương trình nào. Hai lượt tốt 213200 và 213532 vào cua cùng lúc với V12.

### Chỗ vẫn yếu

- Xuất phát ngay sát miệng ngã tư khi góc đã khuất (trục sau cách mép góc khoảng 12 cm): biển quá gần nên không đọc được và xe chạy thẳng, hoặc tìm 3 lần không ra lối rồi dừng `opening_not_found`. **Đặt xe cách góc ít nhất 60 cm.**
- Biển cấm mà chỉ có lối trái: xuất phát cách góc 40–50 cm thì 5/6 ca không khóa được góc và xe chưa rẽ. V12 cũng vậy.
- Biển cấm nằm giữa đường, ngay trước mũi xe, khi chưa khóa được góc: xe dừng hẳn, lý do `no_entry_ahead`. V12 cũng vậy.
- Rẽ sau đèn đỏ chỉ hở 2–3 cm trong mô phỏng, nhỏ hơn sai số của mô hình.

### Phần mã chưa được chạy thử

Đếm từng dòng của các tệp V13 và V13.1 khi chạy test và phát lại: chỉ còn 5 dòng chưa chạy tới, đều là `return` hoặc `continue`. Bốn dòng ở `runtime/jet5_corner_v13.py` (25, 29, 74, 84) bỏ qua một góc không đọc rõ. Một dòng ở `runtime/jet5_guide_v13.py` (103) dùng khi không có cỡ biển.

### Chưa xác minh

- Mọi đường đi thật, quãng lùi thật và ESC đổi chiều trong AUTO.
- Tốc độ xử lý trên Jetson. Trên laptop, ảnh có biển cấm tốn thời gian ngang V12.

## Chép lên xe

Chạy từng lệnh trong PowerShell. Lệnh tạo thư mục riêng `live-v13-1`, dừng nếu thư mục đã có, không động tới `live-v12`.

```powershell
Set-Location 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26'
```

```powershell
$car = 'jetson@jetracer-5'
```

```powershell
scp .local\live-inference-jet5-signs13-1.zip "${car}:~/"
```

```powershell
if ($LASTEXITCODE -eq 0) { ssh $car 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/live-v13-1 && cd ~/Dekisugi/live-v13-1 && python3 -m zipfile -e ~/live-inference-jet5-signs13-1.zip . && sha256sum --quiet -c SHA256SUMS && echo OK' }
```

Phải thấy `OK`. Tắt kernel cũ, mở `Dekisugi/live-v13-1/live_inference.ipynb`, chạy từ đầu và kiểm tra tên `LIVE_JET5_SIGNS_13_1`.

**Quay về V12:** STOP, Shutdown Kernel, mở lại notebook trong `live-v12`. Bản dự phòng trên laptop: `.local/backup-v12-chay-tot-20261225/`.

## Thứ tự thử

Luôn có người giữ STOP và nhìn phía sau xe. Bật tuân theo biển báo, Auto max ít nhất 0,10.

1. **Kê bánh khỏi sàn, đưa biển cấm trước camera** với vạch góc phải trong hình. Đạt: AUTO vẫn chạy, bảng ghi rẽ phải, không có `inference_error`.
2. **Vẫn kê bánh**, cho thấy biển rẽ rồi che vạch mặt đường. Đạt: bánh dừng hẳn, quay lùi, dừng, quay tới; STOP cắt ngay.
3. **Đặt xuống sàn**, cách góc ít nhất 60 cm, một lượt biển rẽ và một lượt biển cấm.

Bước nào không đạt thì thi bằng V12.
