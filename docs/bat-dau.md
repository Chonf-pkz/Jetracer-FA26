# Mở máy lên làm gì

Chép lệnh theo thứ tự từ trên xuống. Ngữ cảnh đầy đủ (thể lệ, xe, các phát hiện): [smartcity-project-context.md](smartcity-project-context.md).

**Hạn (tính từ 15/12/2026):** Shared Lab hết **24/12** (người dùng báo 15/12; thể lệ ghi 19/12), Technical Paper nộp trước **20/12 23:59**, Chung kết **27/12**.

| Tab | Chạy ở đâu | Dùng để | Gõ thêm lệnh vào được không |
|---|---|---|---|
| 1 | Laptop (PowerShell) | chép code, kéo bag về, xem lại | được |
| 2 | Xe | `slam.launch` (LiDAR, motor, camera) | **không**, để nguyên |
| 3 | Xe | xem topic camera (tùy chọn) | được |
| 4 | Xe | kiểm tra cảm biến, rồi chạy node quyết định | được, đến khi chạy node |
| 5 | Xe | ghi bag | được |
| 6 | Xe | cho xe chạy bằng lệnh | được |

Bật nguồn xe, bật công tắc LiDAR (nhìn xem LiDAR có quay không), tắt mọi kernel notebook trên xe (notebook Speed Track giành camera và motor).

## Mở JupyterLab

Mở trên trình duyệt của laptop (14/12: địa chỉ này trả về trang đăng nhập):

```
http://jetracer-5:8888
```

Đăng nhập bằng mật khẩu Jupyter của xe (không ghi vào repo). Nếu không vào được, chuyển tiếp cổng qua SSH, giữ cửa sổ đó mở, rồi vào `http://localhost:8888`:

```powershell
ssh -L 8888:localhost:8888 jetson@jetracer-5
```

Trong JupyterLab:

- **Kernel → Shut Down All Kernels** trước khi bật ROS.
- **File → New → Terminal** mở một terminal trên xe. Terminal này dùng thay cho tab 2 đến 6 được: **bỏ dòng `ssh jetson@jetracer-5`**, các lệnh còn lại chép y như cũ.
- Tab 1 (chép code, kéo bag về) vẫn chạy bằng PowerShell trên laptop.

## Khởi động bằng notebook

Để xem bản đồ trực tiếp, vẽ tuyến và đo sai số theo mốc, dùng [notebook Smartcity F2](smartcity-f2.md).

Khi có xe, chạy các bài trong [checklist thử F2](smartcity-f2.md#checklist-thử-trên-sa-bàn). [F3](smartcity-f3.md) hỗ trợ dựng kịch bản từ bag trên laptop và theo dõi vị trí xe qua bảng F2.

Chép notebook và công cụ điều khiển vào thư mục Smartcity đã có trên xe.

```powershell
scp smartcity_lidar.ipynb tools\lidar_session.py jetson@jetracer-5:~/smartcity-f1/
```

Trong JupyterLab trên xe, mở `~/smartcity-f1/smartcity_lidar.ipynb` bằng kernel Python 3 rồi chạy cell. Bấm **Khởi động ROS**, đợi LiDAR quay ổn định rồi bấm **Kiểm tra cảm biến**. Chọn tốc độ **Khi thoáng** và **Khi né/chậm** bằng m/s trước mỗi lượt. Notebook lưu cấu hình của lượt trong `logs/notebook_gap_*.json`. Có thể chọn **Chạy quan sát** để ghi quyết định khi xe đứng yên. Để lái thật, chọn thời lượng, xác nhận có người đứng cạnh rồi bấm **Tự lái**. Node đếm ngược trước khi phát lệnh. **Dừng node** kết thúc lượt và **Dừng phiên** đóng các tiến trình do notebook mở. Khi dùng notebook để đưa ROS lên, chuyển thẳng đến bước kiểm tra hoặc ghi bag phù hợp, dùng cùng ROS master.

## Tab 1: laptop

**Lệnh ở mục này chỉ chạy trong PowerShell trên laptop** (dấu nhắc `PS D:\...>`). Dán vào terminal của xe (`jetson@jetracer-5:~$`, kể cả terminal Jupyter) sẽ báo `No such file or directory`.

```powershell
cd D:\My-Project\Jetracer-FA26
```

**Chỉ khi code vừa sửa, xe bị khôi phục, hoặc đổi xe** (không thì bỏ qua cả mục này). Hai lệnh `scp` dưới chép **toàn bộ** code hiện tại. Lệnh `mkdir` chỉ cần khi xe chưa có thư mục `smartcity-f1/runtime`. Kiểm tra trên xe xem đã có bản mới chưa:

```bash
ls ~/smartcity-f1/runtime/gap_follow.py ~/smartcity-f1/smartcity_gap.json
```

Báo `No such file` thì chép (hỏi mật khẩu vài lần là bình thường).

```powershell
ssh jetson@jetracer-5 "mkdir -p ~/smartcity-f1/runtime"
```

```powershell
scp tools\decision_node.py tools\show_decisions.py tools\summarize_run.py tools\record_run.py tools\check_bag.py tools\probe_smartcity_topics.py configs\smartcity_avoidance.json configs\smartcity_gap.json configs\smartcity_record_jetracer5.json configs\smartcity_record_jetracer5_decision.json configs\smartcity_record_jetracer5_speed.json jetson@jetracer-5:~/smartcity-f1/
```

```powershell
scp runtime\__init__.py runtime\decision_log.py runtime\obstacle_avoidance.py runtime\gap_follow.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

## Tab 2: LiDAR, motor và camera

```powershell
ssh jetson@jetracer-5
```

Kiểm tra không còn phiên ROS cũ (không in gì là đúng):

```bash
pgrep -af roslaunch
```

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && roslaunch jetracer slam.launch
```

Trên xe-5, `slam.launch` đã mở `/csi_cam_0`. Chỉ chạy phiên SLAM này rồi kiểm tra topic camera trong tab 4. Nếu `gscam` không nạp được, kiểm tra `rospack find gscam` và log tab 2.

Nếu báo `Failed to create CaptureSession`, dừng `slam.launch`, chạy lệnh dưới rồi chạy lại `slam.launch`.

```bash
sudo systemctl restart nvargus-daemon
```

## Tab 4: kiểm tra cảm biến

```powershell
ssh jetson@jetracer-5
```

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost
```

LiDAR khoảng 8 Hz là đúng. Ctrl+C sau vài giây.

```bash
rostopic hz /scan
```

Camera khoảng 20 Hz là đúng. Ctrl+C sau vài giây.

```bash
rostopic hz /csi_cam_0/image_raw
```

Báo `Unable to communicate with master`: tab này chưa chạy dòng `source ... export`, hoặc tab 2 chưa chạy. (`.bashrc` trên xe còn trỏ tên máy cũ, nên tab nào cũng phải `export`.)

## Chốt F1: một lượt đủ camera, LiDAR, quyết định và chuyển động

Đặt xe **trên sàn, phía trước trống ít nhất 2 m**. Node quyết định **chỉ ghi, không điều khiển xe**: thấy vật cản xe cũng không tự dừng.

**Tab 4**, chạy node và để nguyên. Thấy `SHADOW mode` là đã chạy.

```bash
cd ~/smartcity-f1 && python decision_node.py
```

**Tab 5**, ghi 90 giây:

```powershell
ssh jetson@jetracer-5
```

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && df -h ~
```

```bash
python3 record_run.py --preset smartcity_record_jetracer5_decision.json --label f1full --duration 90
```

**Trong lúc đang ghi** (đặt và cất vật cản khi bag đang chạy, không phải trước đó). Dùng hộp cao hơn LiDAR, rộng khoảng 10 cm; đặt xong thì lùi ra sau xe. Mỗi bước giữ khoảng 8 giây, cất hết và đợi tab 4 hiện lại `forward` rồi mới sang bước sau.

| Bước | Đặt gì (khoảng cách tính từ mũi xe) | Tab 4 phải hiện |
|---|---|---|
| a | không đặt gì | `forward` |
| b | 1 hộp chính giữa, cách 0,5 m | `avoid_left` (hoặc `avoid_right` nếu bên phải thoáng hơn) |
| c | hộp giữa 0,5 m + hộp lệch **trái** 40 cm | `avoid_right` |
| d | hộp giữa 0,5 m + hộp lệch **phải** 40 cm | `avoid_left` |
| e | 1 hộp chính giữa, cách 0,15 m | `stop` |

Trái, phải tính theo xe (đứng sau xe nhìn tới). Nếu c ra `avoid_left` và d ra `avoid_right` thì hướng LiDAR đang bị ngược. Tab 4 chỉ in khi trạng thái **đổi**.

1. Làm xong a đến e.
2. Cất hết vật cản (node không làm xe dừng). Vẫn trong lúc đang ghi, sang **tab 6** cho xe chạy 3 giây (tay sẵn sàng nhấc xe). Đo quãng đường bằng thước và ghi lại.

```powershell
ssh jetson@jetracer-5
```

```bash
source /opt/ros/melodic/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && timeout 3 rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.15}, angular: {z: 0.0}}'
```

**Ghi xong:** Ctrl+C node ở tab 4. Ở **tab 5**, kiểm tra bag mới nhất:

```bash
python check_bag.py "$(ls -t runs/*.bag | head -n1)" --topic /scan --topic /csi_cam_0/image_raw --topic /smartcity/decision
```

**Tab 1**, kéo bag và log về (BTC có thể khôi phục xe bất cứ lúc nào):

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/runs/f1full_*" D:\JetRacer-bags\
```

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/logs/decision_*" D:\JetRacer-bags\
```

Đối chiếu quyết định với LiDAR trong bag (tự lấy bag và log mới nhất):

```powershell
$ten = (Get-ChildItem D:\JetRacer-bags\f1full_*.bag | Sort-Object Name | Select-Object -Last 1).BaseName
.venv\Scripts\python.exe tools\check_decisions.py "D:\JetRacer-bags\$ten.bag" --log-dir D:\JetRacer-bags
if ($LASTEXITCODE -ne 0) { throw 'Không xác minh được cặp bag và log' }
```

Xem lại bằng trang HTML:

```powershell
.venv\Scripts\python.exe tools\replay_bag.py "D:\JetRacer-bags\$ten.bag" --odom-topic /odom_raw --out-dir "reports\smartcity-replay\$ten"
start "reports\smartcity-replay\$ten\replay.html"
```

Trang này vẽ LiDAR theo khung của LiDAR, tức **ngược với thân xe** (lệch 180°).

**F1 xong khi:** bag có camera, LiDAR, quyết định và `/cmd_vel`; gần hết quyết định khớp được scan và giống file log; trang phát lại cho thấy xe chạy đúng lúc có lệnh. Gửi Claude kết quả đối chiếu, quãng đường đo được, và nguyên văn mọi lỗi.

Vẫn chờ BTC: định dạng log và ngưỡng chính thức. Camera được ghi trong bag nhưng **chưa đi vào quyết định** (thuộc Bài 1 và 3).

## Cho node tự lái (`--drive`)

Thêm `--drive` thì node **gửi lệnh lái thật**: đi thẳng, lách vật cản, hoặc dừng. Bắt buộc có `--duration` (tối đa 300 giây), đếm ngược 3 giây rồi mới chạy. Ngày 14/12 đã né được hộp hẹp trên xe; sau khi tăng `lane_shift_m` lên 0,4 xe đã rẽ được (người dùng báo).

Giới hạn: không bám làn, lách xong không về lại đường cũ, không thấy vật thấp hơn LiDAR, không dùng camera. Bề rộng và chiều dài xe trong config vẫn là số giả định.

Dừng khẩn: Ctrl+C ở terminal node, hoặc nhấc xe lên.

Chép bản node mới lên xe (PowerShell trên laptop):

```powershell
scp tools\decision_node.py jetson@jetracer-5:~/smartcity-f1/
```

Trên xe: `slam.launch` đang chạy, node chạy bóng đã tắt (Ctrl+C), **không** chạy `rostopic pub` cùng lúc.

**Lần đầu phải kê hổng bánh.** Đặt hộp như bảng ở trên và nhìn bánh trước:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --drive --duration 30
```

| Đặt hộp | Bánh phải làm gì |
|---|---|
| không đặt | quay, lái thẳng |
| giữa 0,5 m + trái 40 cm | bánh trước bẻ **phải** |
| giữa 0,5 m + phải 40 cm | bánh trước bẻ **trái** |
| giữa 0,15 m | bánh ngừng quay |

**Sai bất kỳ dòng nào thì không đặt xe xuống sàn.** Đúng cả bốn: đặt xuống chỗ trống rộng (trống 2 m phía trước và hai bên), một hộp ở giữa cách 1,5 m, chạy thử 8 giây:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --drive --duration 8
```

Muốn có bag thì chạy `record_run.py` ở terminal khác **trước** node.

## Đi theo khoảng trống (`--gap`)

Thay cho hai làn né cố định: xe quét mọi hướng từ -90° đến 90° và lái về hướng trống lệch ít nhất. Không cần đo vật cản, chỉ cần số đo xe (config `smartcity_gap.json`, hiện vẫn là số giả định). **Mới kiểm thử giả lập.** Xe vẫn không lùi được, nên phải thấy khoảng trống từ xa (bắt đầu rẽ khi phía trước còn 90 cm).

Chép từ PowerShell trên laptop (node luôn cần `gap_follow.py`, kể cả khi không dùng `--gap`):

```powershell
scp runtime\gap_follow.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

```powershell
scp tools\decision_node.py tools\show_decisions.py configs\smartcity_gap.json jetson@jetracer-5:~/smartcity-f1/
```

Thử trên xe, không lái:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --duration 15 && python show_decisions.py --every 1000
```

Lần đầu cho lái phải **kê hổng bánh**: lệnh bẻ lái tối đa (`max_steer` 0,6) lớn hơn mức từng thử (0,2). Xem bánh trước có bị kẹt kịch không.

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --drive --duration 20
```

## Chốt F1 khi xe tự lái

Một lượt có đủ camera, LiDAR, quyết định và chuyển động **thật** của xe. Kiểm tra phiên `slam.launch` đang phát cả `/scan` và `/csi_cam_0/image_raw`. Đặt xe ở **điểm bắt đầu trên sa bàn**, đầu xe hướng về phía đi, sẵn sàng đi cạnh xe.

Chép bản node mới (có `--countdown`) lên xe, từ PowerShell trên laptop:

```powershell
scp tools\decision_node.py jetson@jetracer-5:~/smartcity-f1/
```

Bộ ghi chỉ chạy khi `/smartcity/decision` đã có người phát, nên **node phải bật trước**, với đếm ngược dài để kịp bật bộ ghi trước khi xe chạy. Làm hai bước liền nhau, dưới 10 giây:

**Tab 4**, node đếm ngược 30 giây rồi lái 60 giây:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --drive --duration 60 --countdown 30
```

**Tab 5**, bộ ghi 90 giây (ảnh thô khoảng 18,6 MB mỗi giây, cần khoảng 1,7 GB trống: xem `df -h ~`):

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5_decision.json --label f1drive --duration 90
```

Phải thấy `Recording` ở tab 5 **trước khi** tab 4 đếm tới "starts in 5 s". Nếu chưa thì Ctrl+C tab 4 rồi làm lại, vì bag sẽ thiếu đoạn đầu.

Ghi xong (bag 90 giây, xe chạy khoảng 60 giây trong đó), kiểm tra ở tab 5 và tóm tắt lượt chạy ở tab 4:

```bash
python check_bag.py "$(ls -t runs/*.bag | head -n1)" --topic /scan --topic /csi_cam_0/image_raw --topic /smartcity/decision --topic /cmd_vel
```

```bash
python summarize_run.py
```

**Tab 1**, kéo về (BTC có thể khôi phục xe bất cứ lúc nào):

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/runs/f1drive_*" D:\JetRacer-bags\
```

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/logs/decision_*" D:\JetRacer-bags\
```

```powershell
$ten = (Get-ChildItem D:\JetRacer-bags\f1drive_*.bag | Sort-Object Name | Select-Object -Last 1).BaseName
.venv\Scripts\python.exe tools\check_decisions.py "D:\JetRacer-bags\$ten.bag" --log-dir D:\JetRacer-bags
if ($LASTEXITCODE -ne 0) { throw 'Không xác minh được cặp bag và log' }
.venv\Scripts\python.exe tools\replay_bag.py "D:\JetRacer-bags\$ten.bag" --odom-topic /odom_raw --out-dir "reports\smartcity-replay\$ten"
start "reports\smartcity-replay\$ten\replay.html"
```

Lượt này **chưa chứng minh được** "camera đi vào khối ra quyết định" (mục 8.6e): camera được ghi, nhưng quyết định hiện chỉ dùng LiDAR. Chỉ chốt phần ghi liên tục, LiDAR vào quyết định và hành vi xe khớp log.

`--log-dir` tìm log chứa toàn bộ quyết định trong bag theo số thứ tự, timestamp và nội dung. Nếu đã biết file của đúng lượt, có thể chỉ rõ bằng `--log <file.jsonl>`. Log sai hoặc không xác định được một cặp duy nhất sẽ trả mã lỗi.

## Ghi và so sánh các lượt chạy

Mỗi lượt chạy tự lái xong, tóm tắt bằng một lệnh (chép `summarize_run.py` lên xe một lần, từ PowerShell trên laptop):

```powershell
scp tools\summarize_run.py jetson@jetracer-5:~/smartcity-f1/
```

```bash
cd ~/smartcity-f1 && python summarize_run.py
```

Dán kết quả vào [smartcity-nhat-ky-chay.md](smartcity-nhat-ky-chay.md), kèm cảnh đặt và điều bạn thấy. Có nhiều lượt thì `python summarize_run.py logs/decision_A.jsonl logs/decision_B.jsonl` in thêm bảng so sánh.

## Đo tốc độ thật (trước khi tăng tốc)

Tab 5 ở trên (`f1full`, có camera, 90 giây) **không dùng cho việc này**: ảnh thô tốn khoảng 18,6 MB mỗi giây. Để đo tốc độ dùng bộ ghi không camera. **Chưa hiệu chỉnh**, nên làm một lần trước:

1. Dán một đoạn băng keo dài đúng **2 m** trên sàn, thẳng, thoáng, không có vật cản.
2. Chép file lên xe, từ PowerShell trên laptop:

```powershell
scp tools\record_run.py configs\smartcity_record_jetracer5_speed.json jetson@jetracer-5:~/smartcity-f1/
```

3. **Tab 5**, ghi 30 giây (bật trước, đợi hiện `Recording`):

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5_speed.json --label speed --duration 30
```

4. **Tab 4**, đặt xe ở đầu đoạn 2 m, mũi xe sát vạch đầu, rồi chạy. Bấm Ctrl+C ngay khi mũi xe qua vạch cuối. Ghi lại **thời gian đồng hồ bấm tay** và **quãng đường xe thực sự đi** (nếu lệch vạch):

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --drive --duration 20
```

5. **Tab 1**, kéo bag về và đọc tốc độ (đợi tab 5 ghi xong):

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/runs/speed_*" D:\JetRacer-bags\
```

```powershell
$ten = (Get-ChildItem D:\JetRacer-bags\speed_*.bag | Sort-Object Name | Select-Object -Last 1).BaseName
.venv\Scripts\python.exe tools\bag_speed.py "D:\JetRacer-bags\$ten.bag"
```

So tốc độ bằng thước (quãng đường chia thời gian) với tốc độ `/odom_raw`. Lệch ít thì tin `/odom_raw` cho các lượt sau, lệch nhiều thì chỉ dùng số bằng thước. Ghi cả hai vào [nhật ký](smartcity-nhat-ky-chay.md).

## Xe dừng mà không rõ vì sao

Log quyết định ghi cả **vật nào đang chặn** (vị trí, kích thước). Đặt xe đúng chỗ bị lỗi, chạy bóng 15 giây (xe không chạy):

```bash
cd ~/smartcity-f1 && python decision_node.py --duration 15 && python show_decisions.py
```

Cần bản mới của hai file, chép từ PowerShell trên laptop:

```powershell
scp tools\show_decisions.py jetson@jetracer-5:~/smartcity-f1/
```

```powershell
scp runtime\obstacle_avoidance.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

## Ghi một lượt thường (không chạy node)

**Tab 5** (đổi `test` và `30` tùy lượt; ảnh thô tốn khoảng 18,6 MB mỗi giây):

```bash
cd ~/smartcity-f1 && python3 record_run.py --preset smartcity_record_jetracer5.json --label test --duration 30
```

**Tab 1:**

```powershell
scp "jetson@jetracer-5:~/smartcity-f1/runs/test_*" D:\JetRacer-bags\
```

```powershell
$ten = (Get-ChildItem D:\JetRacer-bags\test_*.bag | Sort-Object Name | Select-Object -Last 1).BaseName
.venv\Scripts\python.exe tools\replay_bag.py "D:\JetRacer-bags\$ten.bag" --out-dir "reports\smartcity-replay\$ten"
start "reports\smartcity-replay\$ten\replay.html"
```

Chạy thử logic né trên bag đó (chỉ tính toán trên laptop):

```powershell
.venv\Scripts\python.exe tools\run_avoidance_on_bag.py "D:\JetRacer-bags\$ten.bag" --log "reports\smartcity-avoidance\$ten.jsonl"
```

## Lệnh lái (cẩn thận)

Tab 2 phải đang chạy. Lệnh liên tục như dưới mới thử khi **kê hổng bánh**.

```bash
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.15}, angular: {z: 0.0}}'
```

- Ctrl+C là dừng phát; node `/jetracer` tự đặt lệnh về 0 sau 1 giây.
- `angular.z` dương là rẽ trái, âm là rẽ phải (thử với `0.2`).
- Muốn lệnh vào bag: cho ghi trước, đợi nó bắt đầu rồi mới phát.

## Tắt máy

Đợi bộ ghi đóng bag rồi Ctrl+C **một lần** ở terminal chạy `slam.launch`, hoặc bấm **Dừng phiên** nếu dùng notebook. Còn file `.bag.active` thì đừng xóa. Kéo hết dữ liệu về, rồi:

```bash
sudo poweroff
```

## Việc tiếp theo

Đã xong: ghi bag và phát lại trên laptop, logic né vật cản. Ngày 14/12 xe đã tự lái (`--drive`) và né được hộp hẹp. Sau khi tăng `lane_shift_m` lên 0,4 xe đã rẽ được. **Xe chưa bám làn nên chưa đi hết được sa bàn.**

1. ~~Chốt F1 trên xe~~ Phần ghi và đối chiếu bag xong 15/12 (475/475 khớp log). Còn: node ngưng 0,6–0,8 s khi ghi bag, camera chưa đi vào quyết định.
2. Đo `car_half_width_m` (nửa bề rộng xe) và `car_front_m` (từ tâm xe đến mũi), điền vào `configs/smartcity_avoidance.json`. Hiện là số giả định.
3. Kiểm hướng LiDAR và kết quả né bằng vật đặt có chủ đích ở chỗ trống.
4. Đối chiếu `/cmd_vel` và `/odom_raw` với quãng đường đo thật trên sàn.
5. Khi node chạy bóng cho quyết định đúng, mới tính tới việc cho nó lái.
6. Hỏi BTC Technical Guideline (định dạng log, tham số được chỉnh).
7. Bắt đầu Technical Paper.

## Kiểm tra code trên laptop

14/12: 138 passed, kiểm thử giả lập, không phải kết quả trên xe.

```powershell
.venv\Scripts\python.exe -m pytest (Get-ChildItem tests\test_smartcity_*.py, tests\test_decision_log.py).FullName -q
```

Nếu mất `.venv`:

```powershell
python -m venv .venv
```

```powershell
.venv\Scripts\python.exe -m pip install -r requirements-smartcity-laptop.txt pytest
```

## Tài liệu khác

| Việc | File |
|---|---|
| Speed Track: train, export, đưa model lên Nano | [README.md](../README.md) |
| Runtime và hợp đồng model | [model-contract.md](model-contract.md) |
| Đo lượt chạy Speed Track | [benchmark-protocol.md](benchmark-protocol.md) |
| Duyệt mask làn | [annotation-workflow.md](annotation-workflow.md) |
| Vì sao export segmentation so xác suất | [export-validation.md](export-validation.md) |
| Docker trên Jetson | [docker/jetson/README.md](../docker/jetson/README.md) |
| Bàn giao ngày 16/12 (việc còn lại, thứ tự làm) | [ban-giao-16-12.md](ban-giao-16-12.md) |
| Nhật ký chạy thử theo ngày | [smartcity-nhat-ky-chay.md](smartcity-nhat-ky-chay.md) |
