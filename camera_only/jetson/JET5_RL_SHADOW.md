# JetRacer 5 — kiểm tra policy trên camera, motor tắt

Gói `jet5-rl-shadow.zip` chạy riêng. Không thay model, chương trình khởi động hay dịch vụ của xe. Dừng chương trình lái cũ và ngắt nguồn động lực trước khi đặt xe. Runtime này không mở bộ điều khiển motor, vì vậy nó cũng không thể hủy lệnh ga còn giữ từ tiến trình khác.

## Windows PowerShell

Từ thư mục gốc dự án, tạo bản cài riêng, giải nén và kiểm tra 9 ảnh xe 5. Giữ cửa sổ PowerShell để dùng lại biến `$dest`.

```powershell
$car = 'jetson@jetracer-5'
$dest = 'Dekisugi/rl-' + (Get-Date -Format yyyyMMdd-HHmmss)
$zip = '.local\jet5-rl-shadow.zip'
$hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $zip).Hash.ToLowerInvariant()
ssh $car "mkdir -p ~/Dekisugi && mkdir ~/$dest"
if ($LASTEXITCODE -ne 0) { throw 'SSH failed' }
scp $zip "${car}:$dest/rl.zip"
if ($LASTEXITCODE -ne 0) { throw 'Upload failed' }
ssh $car "cd ~/$dest && echo '$hash  rl.zip' | sha256sum -c - && python3 -m zipfile -e rl.zip . && OPENBLAS_CORETYPE=ARMV8 python3 -m runtime.jet5_rl --source demo"
if ($LASTEXITCODE -ne 0) { throw 'Demo failed' }
```

## Camera thật

Đặt tâm trục sau tại chấm trên sơ đồ `.local/jet5-starts.jpg`, đầu xe theo mũi tên. Đơn vị mét tính từ góc trên trái SVG. Trục x sang phải, trục y xuống dưới. Chọn một điểm mỗi lần chạy. Đẩy xe chậm bằng tay, dừng nếu sai hướng, camera bị dịch hoặc mất khớp bản đồ.

| Tên | x | y | Hướng |
|---|---:|---:|---|
| north-east | 4.90 | 0.615 | sang phải, cua phải |
| north-west | 2.10 | 0.350 | sang trái, cua trái |
| a-north | 2.517 | 2.30 | lên trên, hướng tới A |
| b-south | 4.483 | 0.70 | xuống dưới, hướng tới B |
| a-south | 2.517 | 0.70 | xuống dưới, hướng tới A |
| b-north | 4.483 | 2.30 | lên trên, hướng tới B |

```powershell
$route = 'north-east'
ssh $car "cd ~/$dest && OPENBLAS_CORETYPE=ARMV8 python3 -m runtime.jet5_rl --source csi --route $route --seconds 60"
scp -r "${car}:$dest/logs" ".local\jet5-logs-$(Get-Date -Format yyyyMMdd-HHmmss)"
```

Trong mỗi phiên có ảnh gốc tối đa một ảnh mỗi giây, `latest.jpg` và `frames.jsonl`. Giá trị `simulated_throttle` là đầu ra giả định của policy trong mô phỏng. Ga gửi tới xe luôn bằng 0 trong log và chương trình không ghi lệnh phần cứng. Không suy ra quãng đường từ lệnh đề xuất. Trên xe, pose chỉ được chỉnh cục bộ bằng vạch trắng. `map_edges` chỉ xác nhận có đủ cạnh gần vạch dự đoán. Ảnh độc lập luôn đặt lại trạng thái. Các bộ đếm chạy theo số khung hình, chưa có bảo đảm tốc độ 10 Hz trên Nano.

## Phạm vi kiểm chứng

- Dùng chung Driver, Fusion, Q lùi và thuật toán khớp bản đồ với mô phỏng. Checkpoint gốc `camera_only/sim/runs/jet5-traffic-01/policy.json` không bị ghi đè. Không huấn luyện lại trong lần tích hợp này.
- Các cua hai chiều dùng hình học SVG đặt trước và hệ số bám đường đã học. YOLO chỉ ghi nhận trên đoạn không có giao lộ. Hai chiều chưa chạy liên tục qua giao lộ. Không tự suy ra điểm xuất phát.
- Hai giao lộ A/B giả định vị trí đèn và biển cấm theo mô phỏng, có đèn tại giao lộ thứ hai. Mỗi hướng đầu tiên phải dẫn tới giao lộ kế bên. Đèn xanh đã sáng sẵn phải đợi thấy đỏ rồi xanh. Đèn xanh cố định có thể khiến xe chờ mãi. Đèn thực bố trí khác cần hiệu chỉnh trước.
- Cấu hình đóng gói mặc định dùng góc chúi 6 độ, cao 17 cm, cách trục sau 19 cm và FOV ngang 78 độ. Thông số này chưa được kiểm chứng trên xe 5. Không bật điều khiển vật lý dựa vào kết quả shadow.
- Dữ liệu test là ảnh thật lấy rời rạc. Kết quả trên ảnh không đo được quỹ đạo hay thời gian phản ứng trên xe.

## Tái tạo trên PC trong môi trường mô phỏng

```powershell
$env:PYTHONPATH = (Resolve-Path -LiteralPath '.local/camera-sim-deps').Path
py -B -m camera_only.tools.build_jet5_rl
py -B -m camera_only.sim.eval_jet5_perimeter --out .local/jet5-uncalibrated
py -B -m camera_only.sim.eval_jet5_perimeter --calibrated --out .local/jet5-corrected
py -B -m pytest -q camera_only/sim/test_jet5_runtime.py camera_only/sim/test_traffic_rl.py tests/test_jet5_preview.py
```
