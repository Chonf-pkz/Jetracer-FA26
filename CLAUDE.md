# JetRacer FA26

Đọc [docs/smartcity-project-context.md](docs/smartcity-project-context.md) trước khi làm việc liên quan Smart City. Tài liệu đó ghi thể lệ, sa bàn, xe, F1–F4, các việc đã làm, rủi ro mở và quy tắc làm việc. Lệnh chạy từ lúc mở máy và việc tiếp theo ở [docs/bat-dau.md](docs/bat-dau.md); cập nhật file đó khi xong một việc. Mỗi lượt chạy thử trên sa bàn ghi vào [docs/smartcity-nhat-ky-chay.md](docs/smartcity-nhat-ky-chay.md). Việc còn lại và thứ tự làm: [docs/ban-giao-16-12.md](docs/ban-giao-16-12.md).

Tóm tắt bắt buộc:
- Trả lời bằng tiếng Việt. Ghi rõ phần "đã xác minh trên xe" khác với "kiểm thử giả lập" và "chưa xác minh".
- Chung kết Smart City ngày 26/12/2026 (người dùng báo 25/12; thể lệ ghi 27/12); Technical Paper hạn 20/12/2026 23:59; Shared Lab đến 24/12/2026 (người dùng báo 15/12; thể lệ ghi 19/12).
- Chỉ một sa bàn vật lý. BTC bố trí biển báo và vật cản trong ngày thi. Mã nguồn và trọng số bị niêm phong khi thi.
- Log vận hành phải thể hiện camera và LiDAR liên tục, đi vào khối ra quyết định, và khớp hành vi xe (mục 8.6e của thể lệ). Định dạng chi tiết nằm trong Technical Guideline mà người dùng chưa có.
- Xe (jetracer-5) chạy ROS 1 Melodic đã đo. Xe có `python3` 3.6.9 và `python` 2.7.17 (đo ngày 13/12). Chạy lệnh ROS trên Jetson, không chạy trên laptop Windows.
- Không đổi pipeline Speed Track hay notebook đang chạy. Không phát lệnh motor/servo từ công cụ ghi dữ liệu. Không bịa topic, số đo hay kết quả.
- Không commit khi người dùng chưa yêu cầu.
