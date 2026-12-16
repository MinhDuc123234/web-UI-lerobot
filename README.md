# Web UI điều khiển SO-101

Giao diện dùng cam head và hai model YOLO để nhận diện đèn halogen, tìm lỗ thả và lập đường đi cho tay SO-101. Bạn có thể gắp từng vật hoặc gắp theo thứ tự trên ảnh camera.

> Calibration, rest pose và offset đi kèm được ghi cho một bộ robot và camera cụ thể. Khi đổi robot, camera, bàn hoặc vị trí lắp đặt, cần thiết lập và kiểm tra lại trước khi chạy.

## 1. Cài đặt và mở UI

Trên Windows, cài Python, Node.js và Git. Mở CMD tại thư mục dự án rồi chạy:

```cmd
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
cd ui
npm install
cd ..
node ui\server.mjs
```

Mở **http://127.0.0.1:4173/**. Để dừng server, nhấn `Ctrl+C` trong CMD. Nếu đổi code server hoặc model worker, chạy lại `node ui\server.mjs` và tải lại trang.

Server cần môi trường `.venv` ở gốc dự án. Model halogen mặc định ở `models/vision/yolo26s_1024_halogendetect.pt`; model lỗ thả có thể nạp file `.pt` trong UI.

## 2. Kết nối và calibration robot

1. Cắm robot và cam head. Trên UI, bấm **Kết nối camera** và chọn đúng camera.
2. Nếu cần xác định cổng robot, bấm **Kiểm tra cổng robot**, sau đó rút và cắm lại dây USB robot theo hướng dẫn trên màn hình.
3. Bấm **CALIBRATION** ở góc trên. Đỡ tay, bấm **Dừng và thả torque**, đặt các khớp ở tư thế trung gian rồi bấm **Bắt đầu ghi dải**.
4. Nhẹ nhàng đưa từng khớp qua khoảng sử dụng; không ép qua điểm cứng. Khi các khớp đạt mức tham khảo, bấm **Dừng và xem dải**, kiểm tra rồi **Lưu JSON cho UI**. Nếu có khớp báo lỗi, xử lý và đo lại trước khi tiếp tục.

Code hiện tìm calibration LeRobot theo robot ID `arm_new_right` trong thư mục cache LeRobot của tài khoản Windows. Với robot khác, cần có calibration đúng robot và cập nhật ID tương ứng trong `station/robot_config.py`. Rest pose đang đọc từ `calibration/ui_follower_rest_pose.json`; UI hiện chưa có nút riêng để ghi rest pose mới.

## 3. Ghi 5 điểm camera head

Giữ camera và bàn cố định trong lúc ghi. Trong mục **Điểm camera**, bấm **Ghi điểm camera** để mở bảng hướng dẫn và các dấu X gợi ý trên ảnh:

```text
                 ẢNH CAM HEAD
        ┌─────────────────────────────┐
        │   X 1               X 2     │
        │                             │
        │             X 5             │
        │                             │
        │   X 3               X 4     │
        └─────────────────────────────┘

        1–4: điểm calibration
        5: điểm kiểm tra độc lập
```

1. Chọn các vị trí trên cùng mặt bàn mà **cam nhìn rõ và đầu ngàm thực sự vươn tới**. Dấu X là gợi ý, không bắt buộc phải đúng vị trí đó.
2. Đưa đầu ngàm tới điểm 1 trên bàn. Trên hình camera, **bấm đúng vị trí đầu ngàm**, rồi bấm **Ghi điểm camera** để lưu vị trí ảnh cùng robot state.
3. Lặp lại theo thứ tự 2, 3, 4 và 5. Điểm đã lưu chuyển xanh; điểm kế tiếp màu vàng. Điểm thứ 5 dùng kiểm tra sai số.
4. Xem thông báo **sai số kiểm tra** và **chênh cao TCP**. Nếu điểm chưa chính xác, bấm **Reset điểm camera** để bắt đầu lại; hệ thống lưu bản sao bộ cũ. Sau 5 điểm, có thể ghi thêm các điểm biên mà tay tới được để mở rộng vùng calibration.

Để so sánh tại một vị trí, chấm đầu ngàm trên ảnh rồi bấm **Kiểm tra ngàm / camera**. Các giá trị là ước lượng theo mô hình; vùng giữa các điểm không đảm bảo mọi tư thế đều tới được. Với mỗi đường đi, chương trình vẫn cần tìm được IK trong dải servo.

## 4. Nhận diện và gắp–thả theo thứ tự

```text
  Cam head nhìn xuống bàn

  HALOGEN                     LỖ THẢ
  [1] [2]                     (1) (2)
  [3] [4]                     (3) (4)

  vật 1 → lỗ 1, vật 2 → lỗ 2, ...
```

Các vật và lỗ được sắp theo hàng **từ trên xuống dưới**, trong mỗi hàng **từ trái sang phải** theo ảnh cam head.

1. Kiểm tra cam head đang nhìn thấy vật và vùng thả. Bật YOLO halogen nếu đang tắt; số vật được hiển thị trong mục **Nhận diện và gắp**.
2. Trong **Model nhận diện điểm thả**, nếu chưa có model phù hợp, chọn file `.pt` rồi bấm **Nạp model .pt**. Chỉ nạp model từ nguồn tin cậy. Bấm **Bật nhận diện lỗ** để hiển thị các lỗ trên cam.
3. Kiểm tra các bbox halogen và lỗ, rồi bấm **Gắp theo thứ tự**. Khi nhận diện lỗ đang bật, hệ thống tự chọn điểm thả và lấy số lượt theo số vật/lỗ nhận diện được.
4. Sau mỗi lượt, tay về rest pose và camera nhận diện lại cho lượt kế tiếp. Với model segmentation lỗ trống, hệ thống lưu mask lỗ trước khi gắp, rồi đối chiếu bbox halogen sau khi thả. Nếu chưa khớp và xác định được một vật cần gắp lại, robot thử một lần; trường hợp không rõ sẽ dừng. Bbox chạm mask là ước lượng trên ảnh, không chứng minh vật đã nằm đúng trong lỗ.
5. Dùng **DỪNG ROBOT** để yêu cầu dừng. **DỪNG VÀ THẢ TORQUE** tắt torque sau khi xác nhận; cần đỡ tay và vật trước khi dùng.

Để thả bằng điểm chấm tay, nhập **Số điểm thả**, bấm **Chọn điểm thả** và bấm lần lượt các vị trí trên ảnh. Có thể bấm **Xóa điểm thả** để chọn lại. Đường đi chỉ bắt đầu khi bộ lập kế hoạch tìm được IK; nếu điểm ngoài vùng calibration hoặc không có IK, UI sẽ báo lỗi.

## 5. Chỉnh khi gắp hoặc thả bị lệch

Mở file **`config/grasp_offsets.json`**. Đơn vị là **mm**; các hướng trái/phải/lên/xuống nhìn theo ảnh cam head:

```text
                    LÊN (+ len_anh_mm)
                             ↑
        TRÁI (phai âm)  ←  điểm  →  PHẢI (phai dương)
                             ↓
                   XUỐNG (len âm)
```

Ảnh được chia đôi theo chiều ngang:

```text
       NỬA TRÁI       │       NỬA PHẢI
                      │
       gắp → thả      │   trai_sang_phai
       thả ← gắp      │   phai_sang_trai
```

Trong file:

- `phai_sang_trai`: dùng khi điểm gắp bên phải và điểm thả bên trái ảnh.
- `trai_sang_phai`: dùng khi điểm gắp bên trái và điểm thả bên phải ảnh.
- `gap`: chỉnh điểm gắp từ bbox halogen. `tha_yolo` chỉnh điểm thả từ lỗ YOLO; `tha_cham_tay` chỉnh điểm tự chấm.
- `phai_anh_mm`: tăng để dịch sang phải, giảm để dịch sang trái. Ví dụ `-4` là trái 4 mm.
- `len_anh_mm`: tăng để dịch lên, giảm để dịch xuống. Ví dụ `12` là lên 12 mm.
- `hieu_chinh_robot_x_mm` và `hieu_chinh_robot_y_mm` là offset theo trục robot, được cộng thêm vào offset hướng ảnh của điểm gắp. Chúng không trực tiếp biểu thị trái/phải trên ảnh.
- `cao_tcp_so_voi_ban_mm` và `cao_tcp_khi_tha_so_voi_ban_mm` là cao độ TCP theo mô hình, dùng chung; không phải số đo trực tiếp khoảng cách vật tới bàn.

Hai bộ theo hướng là **giá trị riêng**, không cộng thêm offset ảnh của bộ chung. Nếu hai điểm cùng nửa ảnh hoặc chưa chọn điểm thả, chương trình dùng các mục chung `gap`, `tha_yolo`, `tha_cham_tay` ở đầu file. Hướng được xác định từ tọa độ ảnh trước khi áp offset.

Sau khi sửa, nhấn **Ctrl+S**. Lượt lập kế hoạch tiếp theo sẽ đọc file mới; một đường đi đã lập không tự thay đổi. Nếu sửa JSON sai cú pháp, cần sửa lại trước khi chạy.

## Tệp chính

| Đường dẫn | Công dụng |
| --- | --- |
| `ui/` | Giao diện camera và server cục bộ |
| `station/` | Đọc robot, camera, tính IK và điều khiển |
| `config/grasp_offsets.json` | Offset gắp–thả có thể chỉnh |
| `ui/data/camera_head_samples.json` | Điểm calibration camera đang lưu |
| `calibration/` | Các file calibration và rest pose |
| `models/vision/` | Model YOLO đang dùng |

Nếu gặp lỗi, kiểm tra trạng thái trên UI và cửa sổ CMD; không giả định robot đã gắp hoặc thả thành công chỉ vì chuỗi kết thúc.
