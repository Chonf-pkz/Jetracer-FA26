# Bối cảnh để mở phiên mới • JetRacer 5 • V10

Tôi đang thi xe tự hành trên sa bàn bằng Jetson Nano. Xe hiện dùng là Dekisugi, JetRacer số 5. Phiên này dừng ở bản **LIVE_JET5_SIGNS_10**. Tôi đang tạm ngưng sửa. Hãy đọc tài liệu bàn giao và giữ nguyên V10 cho đến khi tôi yêu cầu triển khai tiếp. Chưa có V11. Không tự bật motor, thay model, khởi chạy RL hay ghi đè bản trên xe.

**Mục tiêu mới** là giúp cả thân xe và các bánh qua cua an toàn, tránh cắt góc đảo, cán mép trắng, đụng chân biển hoặc trụ đèn. Tôi cho phép bám giữa phần đường có thể chạy và mở rộng quỹ đạo trước khi cua. BTC đã bỏ yêu cầu đi bên phải, kể cả trên đường có vạch vàng, nên xe được chạy giữa đường và lấn vạch vàng. Vạch vàng vẫn hữu ích để nhận biết hình học đường. Phân biệt dịch ra giữa đường có chủ đích với xe mất hướng, đi ra vùng đỏ hoặc vào đảo gạch chéo.

**Đọc ba ảnh theo nét tôi vẽ.** Đỏ là đường vào cua quá hẹp làm xe cắt góc. Vàng là phương án ưu tiên, chủ động lấy rộng về phía đối diện hướng rẽ rồi mới đi theo một cung êm vào nhánh đã chọn. Khi mở góc, góc đảo có thể ra ngoài camera trước. Cần nhớ hướng biển đã xác nhận và hình học vừa thấy trong thời gian hữu hạn, kiểm tra bằng tín hiệu đường mới, tránh dừng oan hoặc rẽ mù. Xanh dương là phương án dự phòng nếu đã quá sát góc, dừng rồi lùi có đánh lái để đổi hướng thân xe, quan sát lại rồi tiến. V10 chỉ lùi thẳng một nhịp sau xác nhận phía sau trống. Camera trước không xác minh được vùng sau xe.

**Kết quả thực tế.** Nhận diện và đi theo biển trái, phải, thẳng đã tốt theo đánh giá của tôi. Hãy giữ phần này làm mốc. Biển cấm chưa thử thực tế có chủ đích. Đèn đỏ và xanh lá chưa được phát hiện tin cậy trên xe. YOLO nền chỉ phục vụ hiển thị và ghi log. Cần phân biệt việc đọc được trạng thái đèn với việc sử dụng nó để dừng hoặc đi. Phản hồi chủ yếu của tôi là góc lái lớn, quỹ đạo vào cua hẹp, xe va vào góc trong.

**Dữ liệu đúng phiên** là `records (7).zip` của V10, gồm 6 lượt AUTO và 13 nhịp BACKUP. Xem các lượt `185244` mất góc khi biển trái vẫn còn trong ảnh, `185325` rẽ phải rồi dừng vì vẫn thấy lề đỏ trắng trước mặt (nhiều khả năng là mép xa của ngã T kế tiếp, không phải vật chắn), `185542` thoát cua sớm ở khoảng 69° khi còn hướng ra lề, sau đó mạng bám làn đưa xe vào vùng đỏ. Đối chiếu `185256`, `185400`, `185507`. Dùng bảng `sessions.csv` và tài liệu `README.md` cùng thư mục. Ảnh vẽ là hướng dẫn quỹ đạo của tôi, không phải tọa độ đo từ log.

**Môi trường.** Repo Windows `E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26`, nhánh đang mở khi bàn giao `codex/camera-only-sim`. Notebook thật `live_inference.ipynb` sinh từ `generate_notebook.py`, nằm trên xe ở `~/Dekisugi/live-v10/live_inference.ipynb`. Gói gốc `.local/live-inference-jet5-signs10.zip`. Địa chỉ SSH gần nhất `jetson@10.3.79.106`. Đọc `runtime/jet5_signs.py`, `runtime/jet5_lane.py`, `runtime/controller.py` và `runtime/live_signs.py`. Phiên mô phỏng là việc riêng. Khi tôi yêu cầu làm tiếp, làm theo thứ tự ưu tiên ở dưới. Đừng kết luận xe hết cán vạch chỉ từ phát lại video.

**Thứ tự ưu tiên.** Đo mốc V10 bằng thước và video ngoài, chạy giữa đường thay cho luật làn phải cũ, dừng đèn đỏ và đi khi đèn xanh, kiểm tra lại lối ra sau cua, nhớ góc đảo khi góc ra khỏi ảnh, lấy rộng trước khi cua, cuối cùng là lùi có đánh lái. Cách thử, tiêu chí đạt và điều kiện dừng nằm ở mục 5 của `README.md`. Chưa phương án nào được viết mã.

**Sa bàn và video.** Bản vẽ `sa-ban-7x3m.svg`: đường ngoài 600 mm, đường giữa và nhánh 400 mm, giao lộ 400 × 400 mm. `video-cham-vach.md` liệt kê chỗ xe chạm vạch ở các bản V6 đến V9. Chưa có video ngoài của V10.

**Hỏi tôi trước khi sửa.** Còn hai câu mở: tôi còn vào sa bàn được trước ngày 27/12 không, và có bắt đầu viết V11 không.
