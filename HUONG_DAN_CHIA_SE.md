# Chạy UI camera trên Windows

## Cài đặt

Cần cài Python tương thích với `requirements.txt`, Node.js và Git. Mở CMD trong thư mục dự án:

```cmd
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
cd ui
npm install
cd ..
node ui\server.mjs
```

Mở `http://127.0.0.1:4173` trong trình duyệt. Dừng server bằng Ctrl+C.

## Model và calibration

- UI dùng `models/vision/yolo26s_1024_halogendetect.pt` cho halogen. Model lỗ thả được chọn trong UI; cấu hình hiện tại chỉ tới tệp được ghi trong `models/vision/drop/active.json`.
- Chọn cổng robot bằng nút kiểm tra cổng trên UI. `config/robot_port.json` là cấu hình của máy đã ghi tệp đó.
- `station/robot_config.py` hiện dùng robot ID `arm_new_right` và đọc calibration LeRobot từ thư mục cache của người dùng trên máy đó. Máy mới phải có calibration tương ứng với robot thực và chọn đúng ID; các file calibration cũ không thay thế việc calibration robot mới.
- Các điểm camera, offset và rest pose trong dự án được đo cho bố trí của máy cũ. Cần ghi lại điểm camera, dải servo và rest pose cho bộ robot/camera mới trước khi dùng chức năng gắp. UI hiện chưa có nút ghi rest pose riêng; tệp `calibration/ui_follower_rest_pose.json` đang được bộ lập kế hoạch sử dụng.
- Ngàm, điểm thả và đường đi thực tế cần được kiểm tra trên bộ robot mới; việc clone repository và cài thư viện không đảm bảo cùng kết quả chuyển động.

Thư mục môi trường `.venv`, cache, log và dữ liệu khôi phục dataset không cần đẩy lên GitHub. Chúng được loại bằng `.gitignore` và vẫn có thể tồn tại trên máy gốc.
