# Sáng 26/12: bài LiDAR trên xe ROS, 10 phút

Thay `XE` bằng địa chỉ xe. Chi tiết và cách xử lý lỗi: [ngay-thi-lidar.md](ngay-thi-lidar.md).

## Tối nay

- [ ] Sạc đầy pin xe và laptop. Mang đồ kê bánh, 2 hộp, 1 tấm chắn cao hơn LiDAR.
- [ ] Biết địa chỉ xe, mật khẩu xe và cách đưa laptop vào cùng mạng.

## Sáng mai

**Phút 0. Chuẩn bị.** Bật xe, LiDAR phải quay. Notebook camera: STOP, Kernel → Shutdown.

**Phút 1. Cài.** Laptop, thư mục repo:

```powershell
python tools/deploy_lidar.py jetson@XE
```

Cuối cùng phải là `==READY`. Ghi lại số ở `9 of 10 under ... ms`.

**Phút 2. Bật ROS.** Cửa sổ A, để nguyên đến hết bài (bỏ qua nếu ROS đã bật bằng notebook):

```powershell
ssh -t jetson@XE "bash Dekisugi/lidar-thi/thi.sh ros"
```

**Phút 3. Thử tay, xe đứng yên.** Cửa sổ B:

```powershell
ssh -t jetson@XE
```

```bash
cd ~/Dekisugi/lidar-thi && bash thi.sh
```

Đưa tay trước, trái, phải: `front`, `left`, `right` giảm **đúng bên**. Sai bên thì **không chạy xe**.

**Phút 4. Kê hổng bánh:**

```bash
bash thi.sh --bench
```

Lái trái, lái phải, đứng, rồi bánh **quay lùi**.

**Phút 5. Ngõ cụt.** Đặt xe hướng vào đường có tấm chắn, đứng cạnh xe:

```bash
bash thi.sh --drive --speed 0.3 --duration 40
```

Xe phải tự lùi và quay ra. Nhìn thêm hai dấu hiệu xe tệ hơn mô phỏng:

- **Đi lệch hẳn một bên** trên đường thẳng, hoặc **lùi rất chậm, đứng ì** khi màn hình báo `reverse`: đổi pin đầy hoặc đổi xe nếu được, và thi ở `--speed 0.3`.

**Phút 7. Tổng duyệt đúng lệnh thi**, có hộp trên đường, 60 giây:

```bash
setsid nohup bash thi.sh --drive --speed 0.5 --duration 60 --bag > logs/duyet.txt 2>&1 &
```

```bash
tail -f logs/duyet.txt
```

Đợi dòng `Log:`, Ctrl+C để thoát `tail`, rồi `ls -lh logs`: phải có `run_*.bag`, không còn đuôi `.active`.

**Phút 9. Chốt tốc độ:**

| Kết quả | Tốc độ thi |
|---|---|
| Không chạm ở 0,5, và `9 of 10 under` không quá 125 ms | **0.5** |
| Có chạm, hoặc trên 125 ms | **0.3** |
| Chưa kịp thử | **0.3** |

Không lên 0,8 nếu chưa có hai lượt sạch ở 0,8.

## Lượt thi

```bash
setsid nohup bash thi.sh --drive --speed 0.5 --duration 230 --bag > logs/luot1.txt 2>&1 &
```

Xe chạy sau 5 giây đếm ngược, cộng vài giây khởi động. Lượt hai đổi `luot1` thành `luot2`.

- **Dừng sớm:** `pkill -TERM -f '[l]idar_drive_ros.py'`
- **Khẩn cấp:** nhấc xe, tắt nguồn.
- **Xong lượt:** đợi dòng `Log:` trong `logs/luot1.txt` rồi chép log về laptop, chưa tắt xe:

```powershell
scp -r jetson@XE:Dekisugi/lidar-thi/logs .local/logs-thi
```

## Nếu hỏng

| Thấy | Làm |
|---|---|
| `SELFTEST FAILED` | Không chạy. Dán kết quả cho Claude |
| `the LiDAR node sends nothing` | Ctrl+C cửa sổ A, đợi thoát hẳn, bật lại |
| `already gets commands from ...` | Tắt tự lái trong notebook |
| Bánh không quay lùi, nhưng né vật tốt | Vẫn thi được ở 0.3; gặp ngõ cụt xe sẽ kẹt |
| Lao sát vật mới dừng | Thêm `--stop-distance 0.35` |
