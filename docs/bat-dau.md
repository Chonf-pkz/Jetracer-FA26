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

## Giữ tâm đường bằng LiDAR (`--gap --center`)

17/12, **mới kiểm thử giả lập, chưa chạy trên xe.** Thêm lên `--gap` một lớp đo khoảng cách hai bên tường rồi lái về giữa đường ([runtime/lidar_centering.py](../runtime/lidar_centering.py)). Khi phía trước còn thoáng (`reason` = `clear`) xe lái theo trung điểm hai tường; khi gặp cua hoặc vật cản thì `gap_follow` quyết định như cũ. Lái bằng một tường khi bên kia là ngã rẽ, thẳng khi không thấy tường. Log thêm `center_mode`, `center_offset_m` (tim đường so với xe, dương là bên trái), `center_left_m`, `center_right_m`, `center_wall_deg`.

Chép lên xe (PowerShell trên laptop):

```powershell
scp runtime\lidar_centering.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

```powershell
scp tools\decision_node.py jetson@jetracer-5:~/smartcity-f1/
```

Bước 1, chạy bóng, xe không lái. Đẩy xe bằng tay dọc đường, lúc ở giữa rồi lúc lệch về mỗi bên. `center_offset_m` phải đổi dấu theo bên lệch (xe lệch phải thì dương):

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --center --duration 20 && grep -o '"center_offset_m": [-0-9.]*' "$(ls -t logs/decision_*.jsonl | head -n1)" | awk 'NR%8==1'
```

Bước 2, kê hổng bánh: lệch xe sang trái thì bánh trước phải bẻ phải, và ngược lại. Bước 3, đặt xe xuống đoạn thẳng của sa bàn, có người đi cạnh:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --center --drive --duration 30
```

Đánh giá trên laptop bằng bản đồ đã lưu, không cần xe: `.venv\Scripts\python.exe tools\eval_centering.py tools\f2_recorded_map.json --simulate`. Phần mô phỏng dùng **mô hình quay xe giả định** (bán kính quay chưa đo), chỉ để so hai bộ lái với nhau.

## Lập tuyến theo bản đồ: chọn hướng ở ngã tư và giảm tốc trước cua (`--auto-route`)

17/12, **mới kiểm thử giả lập, chưa chạy trên xe.** Node dựng đồ thị đường tim từ `/map` đang chạy ([runtime/road_graph.py](../runtime/road_graph.py)), lấy vị trí xe từ TF `map → base_footprint`, bám đường tim phía trước 6 m, rẽ theo `--turns` ở từng ngã tư rồi theo `--default-turn`, và hạ tốc độ trước mỗi cua ([runtime/smartcity_planner.py](../runtime/smartcity_planner.py)). Chỉ **hạ** tốc độ mà bộ lái đã chọn, không tăng. Gia tốc phanh dùng để tính (`decel_mps2` 0,25) là giả định, chưa đo. Khi không có pose, xe ra khỏi đồ thị, bản đồ hết (đồ thị chỉ có phần đã quét) hoặc đường bị chặn, bộ lái LiDAR (`--center`) lái thay, và log ghi `route_mode` (`planned` hoặc `base_...`). Đồ thị chỉ có nghĩa khi các khối trong sa bàn được LiDAR vẽ thành tường.

Chép lên xe (PowerShell trên laptop):

```powershell
scp runtime\road_graph.py runtime\smartcity_planner.py runtime\lidar_centering.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

```powershell
scp tools\decision_node.py jetson@jetracer-5:~/smartcity-f1/
```

Bước 1, chạy bóng, xe không lái, đặt xe ở đường có khối hai bên, đẩy tay dọc đường. Node in kích thước đồ thị và thời gian dựng (xem có chậm trên Jetson không). Log có `route_mode`, `plan_left_m`, `plan_corner_m`, `plan_corner_deg`, `plan_speed_cap`, `plan_turns`:

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --center --auto-route --turns left,right --duration 30 && grep -o '"route_mode": "[a-z_]*"' "$(ls -t logs/decision_*.jsonl | head -n1)" | sort | uniq -c
```

Bước 2, kê hổng bánh, lặp lại, xem bánh trước bẻ về hướng đường tim. Bước 3, đặt xe xuống đoạn thẳng trước một ngã tư, có người đi cạnh, đổi `--turns` để thử rẽ trái, phải và đi thẳng, thêm `--drive --duration 30`.

Thử trên laptop, không cần xe: `.venv\Scripts\python.exe -m pytest tests\test_smartcity_planner.py tests\test_smartcity_road_graph.py -q`.

## Lùi có giới hạn khi bị kẹt (`--recover`)

17/12, **mới kiểm thử giả lập, chưa chạy trên xe, chưa biết xe có lùi được không.** [runtime/recovery.py](../runtime/recovery.py) bọc bộ lái ngoài cùng. Khi xe đứng yên 1,0 s (bản đầu 1,5 s) với lý do `route_blocked`, `route_behind_car`, `obstacle_too_close` hoặc `no_better_heading`, và LiDAR thấy đủ chỗ phía sau, xe lùi **thẳng** tối đa `--back-distance` (0,35 m) ở 0,15 m/s (bản đầu 0,10 m/s), đứng 0,3 s (bản đầu 0,5 s), rồi bộ lái quyết định lại từ chỗ mới (tuyến được lập lại). Tối đa 3 lần, vẫn kẹt thì đứng yên với `recovery_exhausted`; chạy tiến 3 s thì đếm lại. Không bao giờ lùi khi cảm biến lỗi (scan cũ, ít điểm hợp lệ, mất scan). Lùi bị hủy nếu phía sau còn dưới 8 cm. Quãng lùi là tốc độ lệnh nhân thời gian, chưa đo bằng thước. Bẻ lái khi lùi mặc định 0 vì chưa biết chiều.

**Trong notebook F2:** có ô **Lùi khi kẹt (chưa kiểm trên xe)**, mặc định tắt. Bật thì nút **Tự lái** và **Chạy quan sát** thêm `--recover --car-rear-m 0.157` (hằng `MEASURED_CAR_REAR_M` trong `tools/lidar_session.py`, đo 17/12 một lần). Ở **Chạy quan sát** xe đứng yên nhưng log vẫn ghi lúc nào nó sẽ lùi. Cần chép `tools/lidar_session.py`, `tools/decision_node.py`, `smartcity_f2.ipynb` và `runtime/recovery.py` lên `~/smartcity-f2/`.

Log: mỗi quyết định có `recovery_rear_free_m` (khoảng trống sau đuôi xe) và `recovery_attempt`; lúc lùi `state` là `reverse`, `reason` là `recovery_backup`, rồi `recovery_done` hoặc `recovery_rear_blocked`, `recovery_no_room`, `recovery_exhausted`.

Chép lên xe (PowerShell trên laptop):

```powershell
scp runtime\recovery.py jetson@jetracer-5:~/smartcity-f1/runtime/
```

```powershell
scp tools\decision_node.py jetson@jetracer-5:~/smartcity-f1/
```

**Trước khi bật `--drive --recover` phải làm đủ ba bước:**

1. Đo `car_rear_m` bằng thước (cách đo ở dưới) và truyền vào `--car-rear-m`. Không có số này node từ chối chạy.
2. Kiểm tra LiDAR có thấy đuôi xe mình không: đặt xe ở chỗ trống hoàn toàn (không vật trong 1,5 m phía sau), chạy bóng 8 giây. `recovery_rear_free_m` phải gần 1,0 (bằng `look_back_m`). Thấp hơn nghĩa là thân hoặc pin che LiDAR phía sau, **chưa được dùng `--recover`**.

```bash
source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && cd ~/smartcity-f1 && python decision_node.py --gap --recover --car-rear-m 0.157 --duration 8 && grep -o '"recovery_rear_free_m": [0-9.]*' "$(ls -t logs/decision_*.jsonl | head -n1)" | sort | uniq -c
```

(`0.157` là số đo ngày 17/12 bằng `tools/measure_clearance.py`, một lần, sát ngưỡng 0,15 m của LiDAR.)

3. **Kê hổng bánh** và gây kẹt (đặt tấm chắn phía trước cách 0,3 m, trống phía sau) rồi chạy `--drive --recover --car-rear-m <số đo> --duration 20`. Phải thấy bánh quay **lùi** sau khoảng 1,5 s. Nếu bánh quay tiến hoặc không quay thì dừng ngay, báo lại: chưa chắc `linear.x` âm là lùi trên xe này.

Chỉ sau đó mới đặt xe xuống sàn, trống phía sau ít nhất 1 m, có người đứng cạnh.

## Giảm giật lái khi né (`steer_rate`, `side_hold_scans`)

17/12, kiểm thử giả lập; **chưa thử trên xe**. Các log `decision_20261217T1312*` và `T1316*` (cruise 0,5, có lùi) cho thấy hướng chọn đổi giữa khoảng −45° và +35° ở **hết lái** (±0,6) cứ 0,1 đến 0,5 s: đây là "rẽ phải liên tục điều chỉnh". Hai khóa mới trong `configs/smartcity_gap.json` (config cũ thiếu khóa vẫn nạp được, đặt 0 là tắt):

- `side_hold_scans` 10: sau khi chọn một phía thì giữ phía đó 10 scan (1,25 s) nếu phía đó còn hướng thông.
- `steer_rate` 0,2: lệnh lái không đổi quá 0,2 giữa hai scan. Đảo từ hết lái này sang hết lái kia mất khoảng 6 scan (0,75 s). Cả hai giá trị **là số khởi điểm**, tốc độ quay thật của servo lái chưa đo.

Trên sa bàn vẽ tay với xe động học mô phỏng (mô hình quay xe là giả định), tổng số lần đảo chiều lái trên 9 tổ hợp vị trí xe và hộp: 9 lần khi không dùng gì, 7 khi chỉ giữ phía, 4 khi chỉ giới hạn tốc độ đổi lệnh, 4 khi dùng cả hai, không lần nào chạm. Nếu xe phản ứng chậm quá với vật xuất hiện đột ngột, hạ `side_hold_scans` hoặc nâng `steer_rate` (tối đa 0,6 là bỏ giới hạn thực tế).

Sau mỗi lần lùi, bộ lái xóa phía rẽ đã nhớ, để lần thử sau không bị buộc theo hướng vừa kẹt.

Chép lên xe (PowerShell):

```powershell
scp runtime/gap_follow.py runtime/recovery.py jetson@jetracer-5:~/smartcity-f2/runtime/
```

```powershell
scp configs/smartcity_gap.json jetson@jetracer-5:~/smartcity-f2/
```

## Xe nhích quá chậm sát vật cản (`creep_speed`)

17/12, kiểm thử giả lập; chưa thử trên xe. Log `decision_20261217T124641Z` (đọc lại trên laptop) có một đoạn **12,9 s** xe lệnh 0,011 đến 0,033 m/s với trống phía trước 0,21 đến 0,24 m: tốc độ thích ứng giảm tuyến tính về 0 khi trống tiến về `stop_distance_m` 0,2 m, nên xe nhích vô tận dù hướng đi còn thông. Khóa mới `creep_speed` trong `configs/smartcity_gap.json` (0,06 m/s, **số khởi điểm chưa đo**) đặt sàn tốc độ khi hướng còn thông và trống lớn hơn `stop_distance_m` cộng 0,01 m (bản đầu dùng 0,03 m và xe vẫn đứng ở trống 0,225 m, trong dải 0,20 đến 0,23, vì tốc độ ở đó còn 0,0075 m/s). Các luật dừng không đổi. Ngoài ra `--recover` coi việc lệnh dưới 0,03 m/s mà không dừng trong 1,5 s là kẹt và lùi. Đặt 0 để về hành vi cũ. Notebook tự hạ nó xuống bằng "Khi né/chậm" nếu bạn đặt tốc độ đó nhỏ hơn.

Chưa biết tốc độ nhỏ nhất mà động cơ thật sự quay (vùng chết của ga). Thử 0,05 đến 0,08 và giữ số nhỏ nhất làm xe nhích đều. Chép lên xe (PowerShell):

```powershell
scp runtime/gap_follow.py jetson@jetracer-5:~/smartcity-f2/runtime/
```

```powershell
scp configs/smartcity_gap.json tools/lidar_session.py jetson@jetracer-5:~/smartcity-f2/
```

## Cách đo `car_front_m`, `car_rear_m`, nửa bề rộng và quãng phanh

**Quy ước:** trong config hiện tại `lidar_x_m` = 0, tức gốc của hệ tọa độ xe là **tâm trục quay của LiDAR**. Vì vậy `car_front_m` là khoảng từ tâm LiDAR tới điểm xa nhất phía trước của xe, `car_rear_m` là tới điểm xa nhất phía sau. Tính cả bộ phận nhô ra (cản, bánh, camera, dây).

**Đo `car_front_m` và `car_rear_m` (thước, 5 phút):**

1. Đặt xe trên mặt phẳng, trải một tờ giấy dài dưới xe. Treo dây dọi từ tâm trục LiDAR xuống giấy và đánh dấu điểm O.
2. Dùng ê-ke dựng một đường thẳng đứng chạm điểm xa nhất phía trước của xe rồi đánh dấu lên giấy (điểm F). Làm tương tự phía sau (điểm R).
3. Rút xe ra, đo O đến F và O đến R dọc theo trục xe bằng thước. Ghi theo mm, làm hai lần lấy số lớn hơn.
4. **Kiểm chéo bằng LiDAR:** đặt tấm chắn phẳng (cao hơn mặt quét, rộng khoảng 80 cm) vuông góc trước xe cách khoảng 0,5 m. Đo bằng thước (a) từ mũi xe tới tấm chắn và (b) từ tâm LiDAR tới tấm chắn; `car_front_m` = b − a. Hai cách phải lệch dưới 1 cm. Làm tương tự phía sau cho `car_rear_m`.
5. Cũng đo nửa bề rộng lớn nhất của xe (tính cả bánh) để điền `car_half_width_m`, và độ lệch ngang của LiDAR so với trục xe (nếu có, điền `lidar_y_m`). Ghi nguồn số đo vào `provenance` của `configs/smartcity_gap.json` và `configs/smartcity_avoidance.json`, chép lên xe, chạy lại test.

**Đo quãng phanh (quãng dừng) cho từng tốc độ (bài 4 của F2):**

Cần số này vì thể lệ không cho vượt 0,30 m/s khi chưa có (xem mục Ga thích ứng trong [smartcity-f2.md](smartcity-f2.md)), và vì ngưỡng dừng an toàn phải suy ra từ nó. **Không cần thước**: quãng dừng lấy từ chính log, bằng khoảng trống LiDAR ngay lúc có lệnh dừng trừ khoảng trống khi xe đã đứng yên (cùng một tấm chắn nên `car_front_m` triệt tiêu). Kiểm thử giả lập; chưa chạy trên xe.

Cấu hình thử (`tools/make_braketest_config.py`, đã tạo sẵn trong `configs/braketest/`): mỗi nấc 0,15 / 0,20 / 0,25 / 0,30 m/s một file, tốc độ lệnh **không đổi**, dừng khi còn 0,6 đến 0,8 m trước tấm chắn, **không có hướng rẽ** (`max_heading_deg` 5, nên gặp tấm chắn chỉ có dừng, không né), không `--adaptive-speed`, không `--recover`. Chỉ dùng để đo, không dùng khi thi.

1. Điều kiện: đúng mặt sa bàn thi, pin sạc đầy (pin yếu làm xe phanh khác), cùng loại bánh và tải như khi thi. Mở notebook F2, bấm **Khởi động ROS** (cần `/jetracer` và `/scan`), **không** có lượt tự lái đang chạy.
2. Tấm chắn: vật **mềm** (xốp, bìa) cao hơn mặt quét LiDAR, **rộng ít nhất 1,2 m**, phẳng, vuông góc với hướng xe, không chừa khe. Đặt cách tâm LiDAR **khoảng 1,8 m** (LiDAR thấy xa tối đa 2,0 m). Xe thẳng hướng vào chính giữa. Một người đứng cạnh xe, tay sẵn sàng bấm công tắc nguồn motor.
3. Chép lên xe (xem lệnh bên dưới), rồi **trên Jetson** chạy một lượt mỗi lần, bắt đầu từ nấc 0,15:
   `cd ~/smartcity-f2 && python decision_node.py --gap --config braketest/smartcity_braketest_0.15.json --drive --duration 25 --countdown 5`
   (đặt `source /opt/ros/melodic/setup.bash && source ~/catkin_ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost` trước, như các lệnh khác). Xe chạy thẳng, dừng trước tấm chắn, đứng yên đến hết 25 s. Đặt lại xe cách tấm chắn 1,8 m cho lượt kế tiếp.
4. **Ít nhất 5 lượt mỗi nấc**, xe không chạm tấm chắn. Chỉ lên nấc cao hơn khi nấc hiện tại không chạm và quãng dừng ổn định. Nếu thấy xe dừng sát tấm chắn (dưới 0,2 m) thì **dừng ở nấc đó**, không lên nấc cao hơn.
5. Kéo log về laptop và tính (PowerShell trên laptop), công cụ tự chọn các log của bài thử này, bỏ lượt hỏng (xe đang rẽ trước khi dừng, log kết thúc trước khi xe đứng yên, tốc độ chưa ổn định), bỏ nấc dưới 5 lượt:

```powershell
.venv\Scripts\python.exe tools\braking_table.py D:\JetRacer-bags --vehicle jetracer-5 --margin 0.10 --out smartcity_braking.json
```

6. Chép `smartcity_braking.json` lên `~/smartcity-f2/` (hostname trong file phải trùng `jetracer-5`). Tốc độ trong bảng là tốc độ **lệnh** ngay trước lần dừng, không phải tốc độ đo; số của nấc là quãng dừng **lớn nhất** trong các lượt của nấc đó. Quãng này gồm độ trễ phát hiện, xử lý và quãng trôi của bánh, đúng thứ `smartcity_braking.json` cần.
7. Số đo có sai số: LiDAR 8 Hz (mỗi scan cách 0,125 s) và `range_min` 0,15 m, nên quãng dừng có độ phân giải khoảng 1 scan nhân tốc độ (0,02 m ở 0,15 m/s, 0,04 m ở 0,30 m/s). Với `margin_m` 0,10 là đủ bù, nhưng ghi số này vào paper như một giới hạn của phép đo.

Cách cũ có thước vẫn dùng được: viết `runs.csv`, mỗi lượt một dòng `đường_dẫn_log,b` (b là khoảng mét đo bằng thước từ tâm LiDAR đến tấm chắn khi xe đã đứng), rồi chạy `braking_table.py runs.csv ...` như trên; công cụ tính quãng dừng = `free` + `car_front_m` − b.

Chép cấu hình thử lên xe (PowerShell trên laptop, bạn nhập mật khẩu):

```powershell
scp -r configs\braketest jetson@jetracer-5:~/smartcity-f2/
```

Kéo log về sau khi chạy xong:

```powershell
scp "jetson@jetracer-5:~/smartcity-f2/logs/decision_*" D:\JetRacer-bags\
```

8. Muốn quãng trôi khi lùi: làm tương tự nhưng cho lùi (sau khi bước 3 của phần `--recover` đạt) và đo thước từ vạch dán lúc phát lệnh dừng.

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

**Cập nhật 17/12 (F2):** bài 1 (né vật) và bài 2 (lùi gỡ kẹt) xong theo người chạy báo, có log. Còn bài 3 (lỗi cảm biến), bài 4 (quãng dừng ở từng nấc, rồi `braking_table.py`), bài 5 (tốc độ thật bằng thước) và bài 6 (một lượt dài có log). Chi tiết ở [checklist F2](smartcity-f2.md#checklist-thử-trên-sa-bàn). Mục 2 ở trên đã đo bằng LiDAR 17/12: `car_front_m` 0,13 và `car_rear_m` 0,157 (sai số khoảng ±0,03 m); `car_half_width_m` vẫn chưa đo.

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
