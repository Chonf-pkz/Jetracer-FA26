# Jet5 V11: chạy giữa đường và dừng theo đèn đỏ

Viết ngày 25/12/2026. **Chưa chép lên xe, chưa chạy động cơ.** Mọi kết quả bên dưới là kiểm thử giả lập hoặc phát lại ảnh cũ. V10 không đổi byte nào; mô tả V10 ở `docs/jet5-v10/README.md`.

## Khác V10 ở đâu

| | V10 | V11 |
|---|---|---|
| Vị trí trên đường | Giữ làn phải | Đường có vạch vàng: bám vạch vàng. Đường không có vạch: giữa hai mép trắng |
| Ở bên trái vạch vàng | Tự dừng (`opposite_lane`) | Không dừng |
| Đèn giao thông | Không ảnh hưởng tới ga | Đèn đỏ thì khóa ga trước vạch qua đường, xanh ổn định thì đi |
| Rẽ theo biển, tránh mép, vùng đỏ, mất góc, STOP, watchdog | Có | Giữ nguyên mã V10 |

Chưa làm trong V11: nhớ góc đảo, tự nới khoảng cách khi rẽ, kiểm tra trước lối ra, lùi có đánh lái.

### Chạy giữa đường

- Đo bằng ảnh của chính khung đang xử lý. Góc chúi camera được tính lại trong lúc chạy vì giá camera đã lệch giữa các lượt.
- Chỉ thấy một mép: dùng bề rộng đường đo được trong 2,5 s gần nhất. Lâu hơn thì trả lái về model như V10.
- Mất vạch: giữ đích cũ 0,35 s rồi chuyển dần về model trong 0,4 s.
- Đích nhảy đột ngột: phải thấy 4 khung liền mới theo, và bắt đầu lại từ lái của model.
- Từ lúc canh góc tới khi rẽ xong, phần rẽ theo biển của V10 cầm lái.

### Đèn

- Đọc màu ngay trong vòng điều khiển. Không dùng và không chờ model YOLO.
- Hai khung đỏ liền, có vạch qua đường nằm ngang trước mặt và cỡ đèn khớp khoảng cách: xe giảm ga, rồi dừng khi camera còn cách vạch 0,38 m. Nếu đèn sắp ra khỏi ảnh thì dừng sớm hơn để còn nhìn thấy đèn đổi màu.
- Chỉ đi lại khi **đúng đèn đã làm xe dừng** xanh 5 khung liền (khoảng 0,2 s ở 25 khung/giây).
- Đang chờ mà không đọc được màu: tiếp tục đứng, lý do `wait_unreadable`. Không có giới hạn thời gian; người giữ xe bấm STOP nếu cần.
- Đã qua vạch: không dừng giữa nút trong 14 s dù đèn đổi.
- **Nút không có đèn** là nút không đọc thấy đèn đỏ nào, nên xe không bị khóa. Hệ quả: **đèn đang tắt cũng được coi là không có đèn và xe đi qua.** Tôi đã thử nhận dạng đèn tắt nhưng phần lớn kết quả là nhận nhầm, nên không đưa vào.

## Công tắc và tham số

Sửa `runtime/jet5_v11.json` rồi khởi động lại kernel. Gõ sai tên hoặc giá trị thì V11 báo lỗi khi nạp model và khóa AUTO. **Các ngưỡng lấy từ ảnh ghi cũ, chưa hiệu chỉnh trên xe.**

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `center_enabled` | true | Tắt thì lái như V10, kể cả tự dừng bên trái vạch vàng |
| `light_enabled` | true | Tắt thì không khóa ga theo đèn |
| `center_max_steer` | 0,60 | Mức lái lớn nhất phần giữa đường được yêu cầu |
| `center_lookahead_m` | 0,50 | Nhìn trước. Xe lắc thì tăng |
| `steer_per_degree` | 0,042 | Quy đổi góc bánh sang lệnh lái. Ước lượng, cần đo |
| `stop_distance_m` | 0,38 | Khoảng cách từ camera tới vạch qua đường khi ra lệnh dừng |
| `red_frames` / `green_frames` | 2 / 5 | Số khung liền để tin màu |
| `lamp_red_ratio` / `lamp_green_ratio` | 1,35 / 1,25 | Độ trội của màu đèn |
| `commit_s` | 14 | Thời gian không dừng lại sau khi vào nút |

Log có thêm: `center_source`, `center_x_m`, `center_steering`, `center_weight`, `horizon_y`, `light_color`, `light_px`, `light_state`, `light_reason`, `light_hold`, `crosswalk_m`. Màn hình có dòng `CENTER … | LIGHT …`.

## Kết quả đã có (không chạy xe)

**Test:** 84 test V11 đạt (26 test mới cho phần giữa đường và đèn, 58 test an toàn của notebook chạy trên notebook V11). 151 test V10 vẫn đạt. Mô phỏng ảnh vẽ: xe lệch 15 cm trên đường ngoài hoặc 7 cm trên đường trong đều về giữa, còn lệch dưới 3 cm.

**Đọc màu đèn trên ảnh thật đã gán nhãn** (592 ảnh, camera xe 5):

| Đèn | Số lượng | Đọc đúng | Bỏ sót | Đọc sai màu |
|---|---|---|---|---|
| Xanh, gần (cao từ 17 px) | 13 | 13 | 0 | 0 |
| Đỏ, gần | 11 | 10 | 1 (nhòe) | 0 |
| Xanh và đỏ, xa | 26 | 0 | 26 (cố ý bỏ qua) | 0 |
| Đèn tắt | 53 | – | – | 0 |

Có 4 vật khác bị nhận là đèn (3 đỏ, 1 xanh). Ngưỡng được chỉnh trên chính bộ ảnh này nên con số trên xe có thể kém hơn.

**Phát lại 6 lượt V10 chiều 24/12** qua video ghi (khoảng 8 khung/giây, đã nén):

| Lượt | Đèn đỏ hướng về xe | V11 khóa ga | Lái giữa đường so với V10 |
|---|---|---|---|
| 185244 | Không | Không | Lệch trung vị 0,14, kéo về vạch vàng |
| 185256 | Không | Không | Không tác dụng (đang rẽ hoặc không đủ vạch) |
| 185325 | Có | Giây 4,9, cách vạch 0,67 m | V10 lái phải tới 0,60 khi xe đã lệch phải; V11 lái trái khoảng 0,10–0,19 |
| 185400 | Không | Không | Lệch trung vị 0,22, kéo về vạch vàng |
| 185507 | Có | Giây 0,1, cách vạch 0,29 m (xuất phát sát vạch) | Không đủ mẫu |
| 185542 | Có | Giây 6,8, cách vạch 0,37 m | Gần như trùng, lệch trung vị 0,01 |

V10 không đọc đèn nên đã chạy qua cả ba lần đèn đỏ. Ba lượt không có đèn đỏ hướng về xe thì V11 không khóa nhầm. Sau khi V11 khóa ga, phần còn lại của video không so sánh được vì xe thật vẫn chạy.

**Thời gian xử lý** trên laptop: V10 khoảng 2 ms, V11 khoảng 2–4 ms mỗi khung, chưa tính model. Trên Jetson chưa đo.

## Chưa biết

- V11 lái xe thật thế nào. Phát lại ảnh cũ chỉ cho biết V11 *muốn* lái ra sao trên đường mà V10 đã đi.
- **Điểm bắt đầu rẽ khi xe ở giữa đường.** Thời gian chờ trước khi rẽ của V10 được chỉnh cho làn phải. Rẽ phải từ đường ngoài là chỗ dễ cắt góc nhất; thử riêng chỗ này.
- Xe dừng cách vạch bao nhiêu, vì chưa có số đo quãng trôi sau khi ngắt ga.
- Chuỗi đỏ sang xanh thật khi xe đang đứng chờ: chưa có đoạn ghi nào. Đèn xanh chỉ mới kiểm trên ảnh rời.
- Tốc độ khung trên Jetson.

## Chép lên xe và quay về V10

**Chỉ làm sau khi Huy đồng ý.** Địa chỉ xe lần cuối biết được là `10.3.79.106`; kiểm tra lại trước khi chép. Chạy trên laptop, trong thư mục code:

```powershell
scp .local\live-inference-jet5-signs11.zip jetson@10.3.79.106:~/Dekisugi/
```

```powershell
ssh jetson@10.3.79.106 "cd ~/Dekisugi && test ! -e live-v11 && mkdir live-v11 && python3 -m zipfile -e live-inference-jet5-signs11.zip live-v11 && cd live-v11 && sha256sum --quiet -c SHA256SUMS && echo OK"
```

Phải thấy `OK`. Thư mục `live-v10` không bị động tới. Trong JupyterLab: tắt kernel V10, mở `Dekisugi/live-v11/live_inference.ipynb`, chạy từ đầu và kiểm tra tên `LIVE_JET5_SIGNS_11`.

**Quay về V10:** bấm STOP, chọn Shutdown Kernel cho notebook V11, mở lại `Dekisugi/live-v10/live_inference.ipynb` và chạy từ đầu.

## Thứ tự thử

Mỗi bước đạt rồi mới sang bước sau. Luôn có một người giữ STOP và đứng sát xe.

1. **Kê bánh khỏi mặt đất, ga 0,10.** Đưa xe nhìn thẳng dọc đường, lệch trái rồi lệch phải khoảng 10 cm.
   Đạt: bánh luôn đánh về phía giữa đường; FPS không dưới 20.
2. **Vẫn kê bánh, trước đèn thật ở nút B.** Để đỏ, tắt, xanh.
   Đạt: 10/10 lần đỏ thì bánh dừng, 10/10 lần xanh thì quay lại, không lần nào tự quay khi đèn đỏ hoặc không đọc được.
3. **Chạy đất, đường thẳng, `light_enabled` = false, Auto max 0,10.** Ba lượt đường trong, ba lượt đường ngoài.
   Đạt: không chạm mép, lệch giữa dưới 5 cm, không lắc tăng dần.
4. **Từng chỗ rẽ, mỗi chỗ ba lượt.** Bắt đầu bằng rẽ phải từ đường ngoài.
   Đạt: không bánh nào chạm viền.
5. **Bật đèn, chạy đất.** Mười lần đỏ rồi xanh, thêm ba lần đổi sang đỏ khi xe đã vào nút.
   Đạt: 10/10 dừng với mũi xe chưa chạm vạch qua đường, 0 lần dừng giữa nút.
6. **Cả vòng**, ba lượt liên tiếp không can thiệp.

Đặt xe ở chỗ nhìn thấy đèn trước khi bấm AUTO. V11 không nhớ đèn đỏ từ lượt trước. Không đạt bước 4 hoặc 5 thì tắt công tắc tương ứng hoặc quay về V10. Ghi mỗi lượt vào `docs/smartcity-nhat-ky-chay.md`.

## Tệp

- `runtime/jet5_center_v11.py`: đo giữa đường. `runtime/jet5_light_v11.py`: đọc đèn và khóa ga. `runtime/jet5_lane_v11.py`: ghép vào V10. `runtime/jet5_v11.json`: tham số.
- `tools/build_jet5_v11.py`: sinh notebook và gói từ gói V10. `tools/replay_jet5_v11.py`: phát lại log cũ.
- `tests/test_jet5_v11.py`, `tests/test_notebook_safety_v11.py`: test. Các tệp trong `tools/` và `tests/` chỉ có trong thư mục code, không nằm trong gói chép lên xe.
