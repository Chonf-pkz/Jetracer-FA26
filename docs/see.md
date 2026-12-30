# SEE: đi theo biển báo và đèn bằng camera

Xe chạy giữa đường, rẽ theo mũi tên, tránh lối có biển cấm và dừng ở đèn đỏ. Mọi quyết định lấy từ ảnh camera của chính lượt chạy: không có bản đồ sa bàn, không có danh sách ngã rẽ.

## Luồng xử lý

| Bước | Mã nguồn | Việc làm |
|---|---|---|
| Bám làn | `runtime/jet5_lane.py`, `runtime/predictor.py` | Mạng MobileNetV3-Small cho góc lái, kèm luật giữ xe khỏi mép đường |
| Giữa đường | `runtime/jet5_center_v11.py` | Đọc hai viền trắng và vạch vàng, tự đo đường chân trời trong lúc chạy |
| Đọc biển | `runtime/jet5_signs.py` | Trái, phải, đi thẳng, cấm vào. Phải thấy nhất quán qua nhiều ảnh mới nhận lệnh |
| Tìm góc rẽ | `runtime/jet5_corner_v12.py` | Trải ảnh xuống mặt sàn, khóa góc đảo gần nhất và theo dõi bằng mét |
| Tính cua | `runtime/jet5_turn_v12.py` | Khi nào đánh lái, có đủ chỗ không, khi nào phải lùi |
| Ra lệnh | `runtime/jet5_guide_v12.py`, `jet5_guide_v13*.py` | Ghép biển với lối rẽ, tìm lối khi chưa thấy, xử lý biển cấm |
| Đèn | `runtime/jet5_light_v11.py` | Khóa ga ở đèn đỏ trước vạch, thả khi xanh. Không bao giờ can thiệp vào lái |

Đuôi `v11`, `v12`, `v13` là các lớp kế thừa nhau, không phải bản sao: V13.2 dùng lại toàn bộ lớp trước.

## Hai notebook

| Notebook | Dùng khi | Trạng thái |
|---|---|---|
| `live_inference_v12.ipynb` | Cần bản đã chạy trên xe | Đội đã chạy tốt trên `jetracer-5` |
| `live_inference_v13_2.ipynb` | Thử bản mới nhất | Mới kiểm thử giả lập và phát lại ảnh, **chưa chạy trên xe** |

V13.2 thêm: tự lùi hoặc nhích để tìm lối mà biển báo có; biển cấm chỉ có lối trái; đọc biển nằm ngay sau khúc cua; gắn mũi tên với lối ngay cạnh biển; phân biệt khúc cua kế tiếp với lối bị chặn. Mỗi phần có công tắc trong `runtime/jet5_v13_2.json`.

## Chạy

1. Chép `runtime/`, `models/`, `camera_only/training/src/` và notebook lên cùng một thư mục trên xe.
2. Mở notebook, chạy các ô thiết lập rồi ô dashboard. Nạp MobileNetV3-Small.
3. Bật tuân theo biển báo, đặt Auto max từ 0,10, chọn AUTO.

**V12 và V13.2 có thể tự lùi, và xe không có cảm biến phía sau khi chạy notebook này.** Kê bánh hổng để thử đổi chiều trước; khi chạy đất phải có người nhìn phía sau và giữ nút STOP. Tắt tự lùi: `"reverse_enabled": false` trong `runtime/jet5_v12.json` và `"back_to_sign_enabled": false` trong `runtime/jet5_v13_2.json`.

Camera của xe khác bị ám hồng ở mép thì thay `CSICamera` bằng `runtime.jet5_mau.camera_class()`; hệ số trong `jet5_mau.json` chỉ đúng cho một xe.

## Kết quả đã đo

- **Biển cấm trên 592 ảnh thật đã gán nhãn:** đọc được 8/8 biển hướng về xe, không nhầm trên 556 ảnh không có biển cấm. Biển xoay nghiêng nhiều đọc được 1/14.
- **Hình học khi rẽ, mô phỏng 500 ca mỗi kiểu:** cách vào cua cũ chạm vạch ở 499 đến 500 ca, V12 còn 1 đến 23 ca. Đây là mô hình, không phải tỉ lệ trên xe.

## Giới hạn

- Thông số ống kính đo trên `jetracer-5` với vị trí camera lúc đó. Đổi giá camera thì phải đo lại.
- Đường nhánh 40 cm chỉ cho khoảng hở lý thuyết khoảng 5 cm, vì xe rộng 18 cm và bán kính quay khoảng 42 cm.
- Vật đỏ gần giàn đèn có thể bị đọc thành đèn đỏ. Xe khi đó đứng yên chứ không chạy nhầm.
