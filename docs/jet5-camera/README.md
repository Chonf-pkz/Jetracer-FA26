# Dùng xe khác nhưng ảnh vẫn giống camera xe 5

Viết ngày 25/12/2026. **Chưa chạy trên xe nào.** Mới kiểm thử giả lập trên laptop.

## Ý tưởng

Notebook V10–V13 lấy ảnh qua thư viện `jetcam` cài trên từng xe, còn thông số ống kính và ngưỡng màu thì đo trên xe 5. Sang xe khác, ba thứ có thể lệch: cách mở camera, góc gá và độ cao, màu.

Bản đóng gói `-cam5` thay đúng một dòng nhập camera trong notebook. Lớp camera mới (`runtime/jet5_camera.py`) làm ba việc cho từng khung hình:

1. Mở camera bằng đúng chuỗi pipeline đã đọc trên xe 5.
2. Nắn góc nhìn, độ cao và tâm ống kính về vị trí camera xe 5.
3. Bù màu từng kênh, kể cả phần ám màu ở giữa hay ở rìa.

**Chỉ notebook của bạn đổi.** Không ghi gì vào `jetcam`, file ISP, `nvargus`, và không phải vặn giá camera. Đội khác mở camera trên xe đó vẫn thấy ảnh như cũ. Tắt kernel là hết.

Số căn được lưu theo số seri của Jetson trong `runtime/jet5_camera.json`:

- Xe 5: giữ ảnh gốc.
- Xe đã căn: ảnh được nắn.
- Xe chưa căn: notebook báo lỗi và không mở camera.

## Chụp hai ảnh

Cần xe 5 bật được camera (LiDAR hỏng không sao).

1. Chọn chỗ thấy **nhiều vạch trên đường và nhiều đồ vật trong phòng**, ví dụ trước vạch qua đường. Tránh chỗ chỉ có nền đen và tường trắng.
2. Đặt xe 5, dán băng dính sát **hai bánh trước và một bên thân xe**. Đây là bước quyết định độ chính xác: đặt lệch 1° thì ảnh căn cũng lệch 1°.
3. Chụp xe 5, nhấc ra, đặt xe mới đúng vào băng dính rồi chụp. Giữ nguyên đèn và đồ vật, không ai đi qua.

Trên cả hai xe, tắt kernel notebook và ROS trước khi chụp. Chạy từng lệnh trong PowerShell trên laptop:

```powershell
Set-Location 'E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26'
```

```powershell
$moi = 'jetson@nano-4gb-jp451'
```

```powershell
New-Item -ItemType Directory -Force .local\camera-can
```

Xe 5:

```powershell
scp tools\jet5_camera_snap.py jetson@jetracer-5:~/
```

```powershell
ssh jetson@jetracer-5 'python3 jet5_camera_snap.py xe5'
```

```powershell
scp -r jetson@jetracer-5:~/cam_xe5 .local\camera-can\
```

Xe mới (`--like` để chụp bằng pipeline của xe 5):

```powershell
scp -r tools\jet5_camera_snap.py .local\camera-can\cam_xe5 "${moi}:~/"
```

```powershell
ssh $moi 'python3 jet5_camera_snap.py xemoi --like cam_xe5'
```

```powershell
scp -r "${moi}:~/cam_xemoi" .local\camera-can\
```

## Căn và đóng gói

```powershell
python tools\fit_jet5_camera.py .local\camera-can\cam_xe5 .local\camera-can\cam_xemoi
```

Mở `.local\camera-can\cam_xemoi\so-sanh.png`. Ô dưới trái phải giống ô trên trái; ô chênh lệch gần như đen, trừ dải rìa.

| Công cụ báo | Làm gì |
|---|---|
| `CHƯA CĂN ĐƯỢC` | Chụp lại ở chỗ nhiều chi tiết hơn |
| Chụp lệch chỗ quá 2 cm | Đặt lại xe đúng băng dính, chụp lại cả hai |
| Không nhìn thấy hơn 4% khung hình | Camera xe mới gá lệch nhiều. Dải đó chỉ là ảnh kéo dài, không phải ảnh thật. Nếu dải nằm ở đáy ảnh hoặc phía hay rẽ thì nên chọn xe khác |
| Cao khác xe 5 quá 2 cm | Mặt đường vẫn đúng, biển báo gần xe lệch vài pixel |

Đóng gói V12 (gói gốc không đổi; dùng lệnh tương tự cho gói V13 khi có):

```powershell
python tools\build_jet5_camera.py .local\live-inference-jet5-signs12.zip
```

```powershell
scp .local\live-inference-jet5-signs12-cam5.zip "${moi}:~/"
```

```powershell
ssh $moi 'mkdir -p ~/Dekisugi && mkdir ~/Dekisugi/live-v12-cam5 && cd ~/Dekisugi/live-v12-cam5 && python3 -m zipfile -e ~/live-inference-jet5-signs12-cam5.zip . && sha256sum --quiet -c SHA256SUMS && echo OK'
```

Phải thấy `OK`. Mở `live_inference.ipynb` trong thư mục đó, chạy cell 1 và 2, rồi kiểm tra:

- Nhãn `LIVE_JET5_SIGNS_12_CAM5`.
- Dòng `Camera: ảnh đã nắn theo xe 5 (... ms mỗi khung, ...)`.
- FPS từ 15 trở lên.

Căn thêm xe khác: chụp xe đó với `--like cam_xe5` rồi chạy lại lệnh căn. File JSON giữ được nhiều xe. Phải căn lại nếu ai đó chỉnh giá camera hoặc xe bị va mạnh.

## Phần này không lo được

- **Lái và ga.** Bán kính quay, độ lệch servo và tốc độ trong `jet5_v12.json` đo trên xe 5. Xe mới phải thử lại: chạy thẳng, rồi một cua trái và một cua phải.
- **Xe `nano-4gb-jp451` chưa chạy được notebook này.** Ngày 25/12 thư viện `NvidiaRacecar` trên xe đó báo `No I2C device at address: 0x60`, mà cell 2 cần nó. Căn camera không sửa lỗi này.
- **Biển báo ở rất gần** khi hai camera cao khác nhau.

## Kết quả

**Đã xác minh trên xe:** chưa có.

**Kiểm thử giả lập (laptop):**

| Bài thử | Trước | Sau |
|---|---|---|
| Cảnh dựng 3 ca: lệch 3–6°, cao ±1,2 cm, tâm ống kính lệch 6–8 px, ám màu | mặt đường lệch 27–46 px | 95% điểm dưới 0,5 px |
| 11 ảnh thật của xe 5, tự xoay tới 3,5° mỗi trục và đổi màu | lệch 6–27 px | 95% điểm dưới 0,4 px |

Bài thứ hai không có sai số đặt xe hay khác độ cao, nên ngoài thực tế sẽ kém hơn. Notebook trong gói đã chạy cell 1 và 2 với camera giả cho cả ba trường hợp: xe 5, xe đã căn, xe chưa căn.

**Chưa xác minh:** toàn bộ phần trên xe thật, thời gian nắn ảnh trên Jetson (laptop khoảng 3 ms mỗi khung), và việc xe chạy tốt như xe 5.
