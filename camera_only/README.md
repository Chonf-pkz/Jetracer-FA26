# Camera cho Smart City

| Thư mục | Nội dung |
|---|---|
| [jetson/](jetson/README_R5.md) | R5: bám hai viền làn và rẽ theo biển qua ROS, suy luận bằng TensorRT |
| [training/](training/README.md) | Thu ảnh, huấn luyện mô hình làn (MobileNetV3 + LR-ASPP) và biển báo (YOLOv8n), xuất ONNX |
| [sim/](sim/README.md) | Mô phỏng 3D cho DECIDE |

R5 là hướng camera qua ROS được trình bày trong bài báo của nhóm. Bản đi theo biển chạy bằng notebook nằm ở [docs/see.md](../docs/see.md).

## Kiểm thử R5 trên PC

Cần `numpy` và `opencv-python`. Chạy từ `camera_only/`:

```powershell
python jetson/r5_offline/test_preview_r5.py
python jetson/r5_offline/test_turn_r5.py
python jetson/r5_offline/test_u_r5.py
Push-Location training; python -m unittest discover -s tests -p "test_camera_*.py"; Pop-Location
```

Trọng số ONNX, ảnh kiểm tra, ROS bag và dữ liệu train không nằm trong Git.
