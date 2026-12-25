# Kết quả chạy thử Smart City

## Huấn luyện phục hồi khi lệch làn và góc gá

Sinh 8.192 ảnh ở tư thế lệch trên bốn tuyến train và gắn nhãn thêm 2.048 ảnh từ rollout của policy trước. Trong cả hai nguồn có 5,630 ảnh đồng thời lệch ngang ít nhất 4 cm và lệch camera ít nhất 3° trên một trục. Giữ ga tham chiếu. Fit nhãn lái trên checkpoint 6.144 bước, sau đó chạy thêm 4.096 bước PPO với learning rate 2,5×10⁻⁵ và giới hạn cập nhật theo KL. [Dữ liệu NPZ](runs/recovery-jet5/recovery-training-data.npz) · [Thống kê dữ liệu](runs/recovery-jet5/recovery-data-summary.json)

Hai checkpoint được chạy lại với cùng hai tuyến, năm góc camera và ba seed giữ riêng. Tổng số lượt hoàn thành 12 → 0 trên 30, lượt hoàn thành sạch 5 → 0, chạm vạch 47 → 42, va chạm 15 → 6, sai nhánh 0 → 0 và vượt đỏ 0 → 0. Ga và xử lý đèn trong cả hai lượt do bộ tham chiếu điều khiển.

Mốc trung gian sau học nhãn phục hồi, trước PPO, hoàn thành 10/30 lượt, có 0 lượt sạch và 3 va chạm. Sau PPO, 24 lượt kết thúc do rời tuyến và 6 do va chạm. Giảm va chạm đi cùng với giảm tỷ lệ hoàn thành. [JSON mốc trung gian](runs/recovery-jet5/heldout-after-imitation.json)

| Kịch bản hoặc góc | Hoàn thành trước → sau | Hoàn thành sạch trước → sau | Va chạm trước → sau |
| --- | ---: | ---: | ---: |
| `left_lean` | 0 → 0 | 0 → 0 | 6 → 3 |
| `nominal` | 6 → 0 | 2 → 0 | 0 → 0 |
| `pitch_down` | 0 → 0 | 0 → 0 | 6 → 0 |
| `pitch_up` | 3 → 0 | 3 → 0 | 3 → 0 |
| `right_lean` | 3 → 0 | 0 → 0 | 0 → 3 |

[JSON trước](runs/recovery-jet5/heldout-before.json) · [JSON sau](runs/recovery-jet5/heldout-after.json) · [Checkpoint PPO 10.240 bước](runs/recovery-jet5/ppo_10240_final.zip) · [Video đối chiếu](runs/recovery-jet5/jetracer-truoc-sau.mp4)


## PPO đa góc với ga tham chiếu

PPO chạy 6.144 bước trên RTX 4050 sau khi khởi tạo CNN từ 4.096 ảnh mô phỏng có nhãn lái của bộ tham chiếu. Hai tuyến held-out được chấm ở năm góc gá với ba seed cho mỗi cặp. Policy chỉ phát lệnh lái. Bộ tham chiếu cấp ga và dừng chờ đèn. Tỷ lệ hoàn thành sạch dùng cả bốn bộ đếm lỗi.

| Mốc | Lượt | Xong | Xong sạch | Chạm vạch | Va chạm | Vượt đỏ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Sau học từ bộ tham chiếu | 30 | 15 | 3 | 39 | 3 | 0 |
| Sau PPO 6.144 bước | 30 | 12 | 5 | 49 | 15 | 0 |

Bộ tham chiếu hoàn thành sạch 10/10 lượt với năm góc và seed 1201. Hai điểm xuất phát tuyến phía nam được sửa trước lượt train được báo cáo. Lượt thử trước đó đã dừng và dùng thư mục riêng. 36 kiểm thử qua.

[Checkpoint PPO](runs/steering-20261222-003350/ppo_6144_final.zip) · [Đánh giá PPO](runs/steering-20261222-003350/heldout.json) · [Đánh giá mốc khởi tạo](runs/steering-20261222-003350/heldout-warm-start.json)


## Camera đa góc và biển theo hai ảnh K4-4

PPO chạy 8.192 bước trên CPU qua bốn kịch bản train với góc gá ngẫu nhiên theo lượt. Log ghi 98 lượt kết thúc, 86 bộ ba góc khác nhau và 1 lượt hoàn thành tuyến lúc train. [Log train](runs/mount-training/episodes-20261221T134301067867Z.monitor.csv) · [Checkpoint](runs/mount-training/ppo_8192_final.zip)

Đánh giá checkpoint trên bốn kịch bản held-out, năm góc cố định, mỗi cặp chạy một lượt với seed 1201. Chạm vạch, va chạm và vượt đỏ là số sự kiện.

| Góc camera | Lượt | Hoàn thành | Hoàn thành sạch | Sai nhánh | Chạm vạch | Va chạm | Vượt đỏ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `nominal` | 4 | 0 | 0 | 0 | 1 | 0 | 0 |
| `pitch_up` | 4 | 0 | 0 | 0 | 1 | 0 | 0 |
| `pitch_down` | 4 | 0 | 0 | 0 | 1 | 0 | 0 |
| `left_lean` | 4 | 0 | 0 | 0 | 1 | 0 | 0 |
| `right_lean` | 4 | 0 | 0 | 0 | 1 | 0 | 0 |
| Tổng | 20 | 0 | 0 | 0 | 5 | 0 | 0 |

Kết thúc theo lý do trong log: timeout (20). Kết quả hiện tại chưa cho thấy policy hoàn thành tuyến khi góc gá lệch. [JSON held-out](runs/mount-heldout.json) · [Ảnh năm góc](runs/mount-angle-views.png)

Bộ điều khiển hình học chạy lại tám kịch bản với biển mới, hoàn thành 8/8 và có 7/8 lượt sạch. Bốn lần chạm vạch thuộc cùng lượt `north_outer_east`. 33 kiểm thử qua. [JSON chạy thử](runs/mount-smoke.json) · [GLB cập nhật](runs/smart-city.glb)

## Lần chạy với cấu hình ban đầu

Kết quả dưới đây thuộc lần kiểm tra trước khi cập nhật kích thước biển và ngẫu nhiên hóa góc gá.

## Kết quả tổng hợp

| Nhóm hoặc kịch bản | Lượt | Hoàn thành | Sai nhánh | Chạm vạch | Va chạm | Vượt đỏ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Tham chiếu, chạy thử cả 8 kịch bản | 8 | 8 | 0 | 4 | 0 | 0 |
| Tham chiếu, chỉ held-out | 12 | 12 | 0 | 0 | 0 | 0 |
| PPO ảnh RGB, chỉ held-out, 768 bước | 12 | 0 | 0 | 24 | 0 | 0 |

Bộ điều khiển tham chiếu có quyền đọc tuyến, vị trí và pha đèn. PPO nhận ảnh RGB 160×90. Kết quả PPO dùng checkpoint sau lượt kiểm tra train 512 bước rồi resume thêm 256 bước trên CPU. Lượt đánh giá chọn action xác định và dùng seed 1201–1203 cho mỗi kịch bản held-out. Các kịch bản train bắt đầu ở giao lộ A hoặc đi về đông trên vòng ngoài. Các kịch bản held-out bắt đầu ở giao lộ B hoặc đi về tây trên vòng ngoài.

Các cột lỗi là tổng số sự kiện. Một lượt có thể chạm vạch nhiều lần. Tỷ lệ lượt có ít nhất một lỗi và lý do kết thúc từng lượt nằm trong JSON.

- Chạy thử một lượt cho mỗi kịch bản với seed 42. Bốn lần chạm vạch đều ở cùng lượt `north_outer_east`, là hướng ôm làn trong của đường vòng. [Chi tiết JSON](runs/smoke.json)
- Bộ tham chiếu hoàn thành sạch 12/12 lượt held-out. [Chi tiết JSON](runs/heldout-reference.json)
- PPO ngắn hoàn thành 0/12 lượt và chạm vạch trong cả 12 lượt. Checkpoint dùng để xác minh việc lưu, nạp và tiếp tục huấn luyện. [Chi tiết JSON](runs/heldout-ppo.json) · [Checkpoint 768 bước](runs/ppo-smoke/ppo_768_final.zip)

## PPO theo kịch bản held-out

| Nhóm hoặc kịch bản | Lượt | Hoàn thành | Sai nhánh | Chạm vạch | Va chạm | Vượt đỏ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| b_left_signal | 3 | 0 | 0 | 6 | 0 | 0 |
| b_right_clutter | 3 | 0 | 0 | 3 | 0 | 0 |
| b_straight_glare | 3 | 0 | 0 | 6 | 0 | 0 |
| north_outer_west | 3 | 0 | 0 | 9 | 0 | 0 |

## Kiểm tra hình học và camera

- Đọc lại GLB 2.0 có 132 lưới, một texture nhúng, camera `JetRacer onboard` và mặt in 7 × 3 m. Scene GLB và ảnh tổng thể được dựng lại theo cấu hình biển hiện tại.
- So ảnh 640×360 `frame_1797579652545068800.png` từ `camera_preview_samples.zip` với ảnh ảo ở vị trí reset của `a_left`. Mặt sàn chiếm phần dưới ảnh, biển rẽ trái đọc được bên phải và sọc qua đường hiện rõ. Ảnh thật có độ chói mạnh và nếp phản quang trên tấm in. Ảnh ảo lấy ở vị trí và khoảng cách tới biển khác, với phối cảnh pinhole. [Ảnh đối chiếu](runs/camera-comparison.jpg)
- Video tham chiếu cho thấy khung kim loại, hộp điều khiển phía trên, một đèn tròn treo bên phải mỗi hướng và pha tắt giữa đỏ và xanh. Trong đoạn tĩnh cuối clip, đỏ tắt khoảng 28,4 s và xanh bắt đầu khoảng 30,4 s.
- 31 kiểm thử qua, gồm 4 kiểm thử simulator và 27 kiểm thử camera-only của repo. Các kiểm thử simulator xác minh ảnh thay đổi khi xe chạy, mô hình trễ lái và các tình huống có chủ đích vượt đỏ, đi sai nhánh và va chạm.

Trước khi train dài, đo chiều cao tâm quang học, góc chúi, FOV hiệu dụng và vị trí camera so với trục sau của `jetracer-5`. Giá trị tạm của camera là 0,17 m, 6°, 78° ngang và 0,19 m về trước trục sau. Các thông số xe, khung đèn và mặt biển nằm trong cùng cấu hình. [Cấu hình mô phỏng](config.json)

