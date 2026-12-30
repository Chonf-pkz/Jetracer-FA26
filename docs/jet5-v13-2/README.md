# Jet5 V13.2: sửa các chỗ V13.1 hỏng trên sa bàn thi

Viết ngày 26/12/2026. **Chưa chép lên xe, chưa chạy động cơ.** V10 đến V13.1 không đổi mã.

Sa bàn thi chính thức được dựng lại từ ảnh chụp ngày 26/12 (vị trí biển ước lượng, sai số 5–8 cm) trong `tests/jet5_thi_world.py`. Chạy thử bằng `tools/simulate_thi.py`.

## Đã đổi gì

Mỗi mục có công tắc riêng trong `runtime/jet5_v13_2.json`, trừ hai mục cuối. Không có bản đồ cứng, mọi quyết định lấy từ ảnh.

1. **Biển cấm chỉ có lối trái (biển 7).** V13.1 dừng hẳn vì `no_entry_ahead`. V13.2 xét bên phải: nếu dọc bên phải có vạch trắng liền và nền đỏ sát ngoài vạch thì không có lối, xe tìm lối trái. Có lối phải thì vẫn rẽ phải như V13.1. Công tắc `ban_side_enabled`.
2. **Biển ngay sau cua (1→2, 5→6).** Xe đọc biển trong lúc đang rẽ, nhớ chỗ của biển và dùng khi rẽ xong. Công tắc `next_sign_enabled`.
3. **Mũi tên thuộc về lối ngay cạnh biển.** Trước đây xe có thể rẽ ở ngã tư nằm trước biển. Công tắc `sign_near_corner_enabled`.
4. **Khúc cua ngay sau ngã rẽ (sau biển 3).** Viền đỏ còn xa là khúc cua kế tiếp, không phải lối bị chặn. Công tắc `far_border_enabled`.
5. **Biển nằm bên hông xe sau khi rẽ (9→10).** Xe dừng, **lùi thẳng tối đa khoảng 50 cm**, đứng yên đọc biển rồi đi tiếp. Công tắc `back_to_sign_enabled`.
6. Bộ đếm quãng đường của V13 đứng lại ở 3 m, nên biển không bao giờ "gần lại". Đã sửa.
7. Sai lệch dự tính tới 1,5 cm không còn làm xe dừng vì `turn_no_room`.

**Xe không có cảm biến phía sau. Khi thử mục 5 phải có người đứng nhìn sau xe.** Muốn bỏ hành vi này, đặt `"back_to_sign_enabled": false`; khi đó xe sẽ không đọc được biển 10 sau biển 9.

## Kết quả

### Đã xác minh trên xe

Chưa có gì cho V13.2. V12 là bản duy nhất trong nhóm này đã chạy tốt trên xe. **Chưa bản nào từng tự lùi trên xe.**

### Kiểm thử giả lập

Một vòng liền từ đường bắc, đúng thứ tự 11 biển:

| Bản | Đi hết vòng | Ghi chú |
|---|---|---|
| V13.2 | 10/10 | 225-255 giây; 3/10 lượt chạm vạch, nặng nhất 2,7 cm, ở chỗ rẽ biển 7; các lượt khác chỉ hở 0,2-2,4 cm |
| V13.1 | 0/4 | dừng sau biển 3 (3 lượt), đi thẳng ở biển 5 (1 lượt) |
| V12 | 0/4 | đi thẳng qua biển 2 cả 4 lượt |

- Ảnh thật của lượt 202201: biển cấm có lối phải vẫn ra lệnh rẽ phải.
- Test an toàn notebook V13.2: 63/63 đạt.
- V13.2 chưa thử lại riêng từng biển với 5 chỗ xuất phát.

### Chưa xác minh

- Mọi đường đi thật, quãng lùi thật và ESC đổi chiều trong AUTO.
- Bốn khúc cua của đường ngoài: mô phỏng dùng phần lái thay cho mạng bám làn, không chạy mạng thật.
- Vị trí thật của biển, đèn và ánh sáng. Biển lệch hơn 5–8 cm so với ảnh có thể cho kết quả khác.
- Biển số 12 (cạnh trên, gần góc đông bắc) chỉ thấy mặt sau nên không được tính.
- Tốc độ xử lý trên Jetson.

## Chép lên xe

Chạy từng lệnh trong PowerShell. Lệnh tạo thư mục riêng `live-v13-2`, dừng nếu thư mục đã có, không động tới `live-v12`.

```powershell
Set-Location 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26'
```

```powershell
$car = 'jetson@jetracer-5'
```

```powershell
scp .local\live-inference-jet5-signs13-2.zip "${car}:~/"
```

```powershell
if ($LASTEXITCODE -eq 0) { ssh $car 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/live-v13-2 && cd ~/Dekisugi/live-v13-2 && python3 -m zipfile -e ~/live-inference-jet5-signs13-2.zip . && sha256sum --quiet -c SHA256SUMS && echo OK' }
```

Phải thấy `OK`. Tắt kernel cũ, mở `Dekisugi/live-v13-2/live_inference.ipynb`, chạy từ đầu và kiểm tra tên `LIVE_JET5_SIGNS_13_2`.

**Quay về V12:** STOP, Shutdown Kernel, mở lại notebook trong `live-v12`. Bản dự phòng trên laptop: `.local/backup-v12-chay-tot-20261225/`.

## Thứ tự thử

Luôn có người giữ STOP và nhìn phía sau xe. Bật tuân theo biển báo, Auto max ít nhất 0,10.

1. **Kê bánh khỏi sàn**, đưa biển rẽ trước camera rồi che vạch mặt đường. Đạt: bánh dừng hẳn, quay lùi, dừng, quay tới; STOP cắt ngay.
2. **Biển 7**, đặt xe ở khúc cua tây bắc. Đạt: xe rẽ trái vào đường giữa.
3. **Biển 9 rồi 10**, đặt xe trên đường giữa, trước ngã tư B. Đạt: rẽ phải, dừng, lùi, đọc biển, rẽ trái.
4. **Biển 1 rồi 2 rồi 3.** Đạt: rẽ trái, rẽ trái, rẽ phải, qua khúc cua đông nam không dừng.
5. **Một vòng liền.**

Bước 1 không đạt thì không dùng V13.2 hay V13.1, vì cả hai đều tự lùi.
