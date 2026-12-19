# Smartcity F3 trên laptop

F3 có chế độ dựng kịch bản từ lượt đã ghi và chế độ xem xe trực tiếp qua F2. File kịch bản lưu các đối tượng và hướng lưu thông theo mét trong frame `map`.

## Mở giao diện

Từ PowerShell ở thư mục gốc repo, chạy:

```powershell
python tools/build_f3_dashboard.py
Invoke-Item .\reports\smartcity-f3\index.html
```

Bản HTML mở trực tiếp, không cần ROS, Jetson, máy chủ web hay Internet. Lệnh mặc định phát theo thứ tự mẫu. Nếu có CSV quỹ đạo F2 tương ứng, truyền `--trajectory` để dùng timestamp trong bag và góc yaw của SLAM.

```powershell
python tools/build_f3_dashboard.py --map .\tools\f2_recorded_map.json --trajectory "D:\du-lieu\f2_trajectory.csv"
```

CSV cần `bag_s,map_x_m,map_y_m,map_yaw_deg` và phải khớp cùng lượt, cùng mẫu với bản đồ. Công cụ từ chối ghép hai nguồn lệch nhau.

## Tạo và kiểm tra một bố trí

1. Bấm **Vật cản** hoặc **Biển báo**, rồi bấm vị trí trên bản đồ. Dùng **Chọn và kéo** để dời đối tượng. Chỉnh tọa độ, góc, loại biển hoặc kích thước ở bảng bên phải.
2. Bấm **Hướng lưu thông**, chọn điểm đầu và điểm cuối. Chọn một/hai chiều trong bảng thuộc tính. **Đảo hướng** đổi đầu và cuối đoạn.
3. Đặt tên rồi **Xuất JSON**. Dùng **Nạp JSON** để mở lại. Kịch bản gắn với đúng lưới bản đồ đã dùng khi tạo.
4. Kéo thanh thời gian hoặc bấm **Phát lại** để xem vị trí xe đã ghi bên cạnh bố trí mới. Chuyển động phát lại vẫn là quỹ đạo từ bag.

## Xem xe trực tiếp từ F2

1. Nếu F2 đã có trên xe, chép hai file bảng F2 và mẫu trang F3 từ thư mục gốc repo trên PC. Nếu cài mới, làm theo [cách cài F2](smartcity-f2.md) trước.

   ```powershell
   scp tools/f2_dashboard.py tools/f2_map.html tools/f3_scenario.html jetson@jetracer-5:~/Dekisugi/smartcity-f2/
   ```

2. Trong notebook F2, khởi động ROS rồi bấm **Mở bảng F2**. Nếu dùng phiên được mở từ bản cũ, bấm **Dừng phiên** trước khi khởi động lại.
3. Mở chuyển tiếp cổng SSH trên PC và giữ cửa sổ đó chạy trong lúc xem.

   ```powershell
   ssh -N -o ExitOnForwardFailure=yes -L 8765:127.0.0.1:8765 jetson@jetracer-5
   ```

4. Mở [F3 trực tiếp](http://127.0.0.1:8765/f3), hoặc vào bảng F2 và bấm **Xem xe trực tiếp trong F3**. Dấu chấm và mũi tên biểu diễn vị trí và hướng xe trong frame `map` của phiên SLAM hiện tại. Chế độ này chỉ đọc, mở được khi xe đứng yên.

| Trạng thái | Giao diện |
|---|---|
| Lưới không cập nhật trong 6 giây | Báo bản đồ cũ, giữ lưới cuối cùng. SLAM có thể cập nhật lưới thưa khi xe đứng yên |
| Chưa có TF hoặc TF cũ hơn 0,5 giây | Báo mất vị trí, ẩn dấu xe và tọa độ. Bản đồ vẫn hiển thị nếu đã nhận |
| TF còn mới nhưng vị trí ra ngoài lưới đang xem | Báo ngoài vùng bản đồ, giữ tọa độ và góc xe |
| Trang PC không nhận phản hồi từ F2 | Báo mất kết nối, ẩn vị trí, giữ lưới cuối với cảnh báo và tự thử lại |
| Đổi phiên ROS hoặc tiến trình SLAM | Đợi lưới thuộc phiên mới rồi mới vẽ lại vị trí |

## Thử khi có xe

1. Chờ có lưới và TF, so X/Y và hướng giữa hai bảng F2 và F3. Đối chiếu cả khi xe đứng yên và khi đổi vị trí trên sa bàn.
2. Tắt chuyển tiếp SSH trong khi để trang mở. Kiểm tra cảnh báo xuất hiện và dấu xe biến mất. Mở lại tunnel và kiểm tra trang tự cập nhật.
3. Kết thúc phiên ROS rồi mở lại. Kiểm tra F3 chờ dữ liệu, sau đó nhận bản đồ và vị trí thuộc phiên mới.

Phần trực tiếp đã kiểm tra trên PC bằng nguồn ROS giả lập. Việc đo sai số ngoài sa bàn và xác minh kết nối Jetson còn chờ xe. Chỉnh kịch bản dùng bản HTML offline. Để thử xe phản ứng với biển và vật cản, đặt chúng thật trên sa bàn.
