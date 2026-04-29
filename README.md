# MDS Robot Vision — Hướng Dẫn Đọc Dự Án

Dự án điều khiển robot UR3 tránh vật cản theo thời gian thực bằng camera Dahua.  
Thuật toán sử dụng **Modulation-based Dynamical Systems (MDS)** trên mặt phẳng XZ.

---
(GIT CLONE SOURCE VÀO C:\Program Files\HuarayTech\MV Viewer\Development\Samples\Python\IMV\opencv_byGetFrame)
## 1. Cấu Trúc Thư Mục

```
project/
│
├── mds_main.py          # File chính — vòng lặp điều khiển chính
├── DetectEllipsoid.py   # Module phát hiện vật cản hình ellipse
├── DetectSquare.py      # Module phát hiện target hình vuông
├── dahua_control.py     # Wrapper điều khiển camera Dahua
├── calib.py             # Calibration: tính ma trận H (pixel → robot)
│
└── MVSDK/               # SDK camera Dahua (thư viện cấp thấp)
    ├── IMVApi.py        # Python wrapper gọi DLL/SO của SDK
    ├── IMVDefines.py    # Hằng số, struct, enum của SDK
    └── __init__.py
```

---

## 2. Sơ Đồ Quan Hệ Giữa Các File

```
MVSDK/IMVDefines.py
        ↓ (import hằng số, struct)
MVSDK/IMVApi.py
        ↓ (import class MvCamera)
dahua_control.py        →   DahuaCamera (thread đọc frame liên tục)
        ↓
        ↓ frame (numpy BGR)
        ↓
        ├─→ DetectEllipsoid.py   →  (x, z, a, b) các vật cản hình ellipse
        ├─→ DetectSquare.py      →  (x, z, cạnh) vị trí target hình vuông
        │
mds_main.py  ←── calib.py (cung cấp ma trận H)
        ↓
   Thuật toán MDS → lệnh tốc độ → Robot UR3 (RTDE)
```

---

## 3. Quy Trình Đọc Hiểu (Gợi Ý Thứ Tự)

**Bước 1 — Hiểu SDK camera (cơ bản, không cần đọc kỹ)**

Đọc lướt `MVSDK/IMVDefines.py` để biết các kiểu dữ liệu (`IMV_Frame`, `IMV_DeviceList`...).  
Đọc lướt `MVSDK/IMVApi.py` để biết đây là lớp Python bọc ngoài thư viện C (DLL/SO).

**Bước 2 — Hiểu cách dùng camera**

Đọc `dahua_control.py`. File này tạo class `DahuaCamera` giúp ẩn đi toàn bộ phức tạp của SDK,  
chỉ cần gọi `cam.open()` → `cam.read()` → `cam.close()`.

**Bước 3 — Hiểu calibration**

Đọc `calib.py`. File này dùng một lần để tính ma trận homography `H`  
chuyển đổi tọa độ pixel (ảnh camera) sang tọa độ thực (m) của robot.

**Bước 4 — Hiểu hai module phát hiện vật thể**

Đọc `DetectEllipsoid.py` và `DetectSquare.py`.  
Đây là phần xử lý ảnh: nhận frame → trả về vị trí + kích thước vật thể.

**Bước 5 — Đọc file chính**

Đọc `mds_main.py`. File này tổng hợp tất cả các module trên vào vòng lặp điều khiển hoàn chỉnh.

---

## 4. Giải Thích Từng File

---

### `MVSDK/IMVDefines.py` — Định Nghĩa SDK (Cơ Bản)

File định nghĩa tất cả hằng số, enum và struct dùng trong SDK camera Dahua.  
Được viết bằng `ctypes` để ánh xạ sang kiểu dữ liệu C.

Các thành phần chính:
- `IMV_OK = 0` — mã trả về khi thành công
- `IMV_EInterfaceType` — enum loại interface kết nối (USB, GigE...)
- `IMV_Frame` — struct chứa dữ liệu một frame ảnh thô từ camera
- `IMV_PixelConvertParam` — struct tham số chuyển đổi định dạng pixel
- `IMV_DeviceList` — struct danh sách thiết bị tìm thấy

> Không cần đọc kỹ file này. Chỉ cần biết: nó cung cấp "từ điển kiểu dữ liệu" cho `IMVApi.py`.

---

### `MVSDK/IMVApi.py` — Python Wrapper Cho SDK Camera (Cơ Bản)

File bọc (wrapper) toàn bộ hàm C của SDK Dahua thành class Python `MvCamera`.  
Khi load, file này tự động tìm và nạp file thư viện:
- Windows: nạp `MVSDKmd.dll`
- Linux: nạp `libMVSDK.so`

Class `MvCamera` cung cấp các phương thức:
- `IMV_EnumDevices()` — tìm danh sách camera đang kết nối
- `IMV_CreateHandle()` / `IMV_DestroyHandle()` — tạo/hủy kết nối
- `IMV_Open()` / `IMV_Close()` — mở/đóng camera
- `IMV_StartGrabbing()` / `IMV_StopGrabbing()` — bắt đầu/dừng nhận frame
- `IMV_GetFrame()` / `IMV_ReleaseFrame()` — lấy và giải phóng frame
- `IMV_PixelConvert()` — chuyển ảnh thô sang định dạng BGR (OpenCV)
- `IMV_SetEnumFeatureSymbol()` — cấu hình camera (trigger mode, v.v.)

> Không cần đọc kỹ. Chỉ cần biết: `MvCamera` là cầu nối giữa Python và driver camera.

---

### `dahua_control.py` — Điều Khiển Camera (Đọc Kỹ)

File tạo class `DahuaCamera` bọc ngoài `MvCamera`, đơn giản hóa việc sử dụng camera.

**Cơ chế hoạt động:**

Khi gọi `cam.open()`, camera được khởi tạo và một **thread nền** (`_update_frame`) bắt đầu chạy song song.  
Thread này liên tục lấy frame từ camera, chuyển sang numpy array BGR, và lưu vào `self.frame_data`.  
`threading.Lock` được dùng để tránh xung đột giữa thread camera (ghi) và vòng lặp chính (đọc).

**API sử dụng:**
```python
cam = DahuaCamera(index=0)
cam.open()           # khởi động camera + thread nền
frame = cam.read()   # lấy frame mới nhất (numpy array H×W×3 BGR)
cam.close()          # dừng camera an toàn
```

**Luồng xử lý dữ liệu trong thread:**
```
IMV_GetFrame() → raw data → IMV_PixelConvert() → BGR → numpy array → self.frame_data
```

---

### `calib.py` — Hiệu Chỉnh Camera–Robot (Chạy Một Lần)

File này dùng để tính **ma trận homography H** — ánh xạ từ tọa độ pixel (ảnh camera) sang tọa độ thực (m) trong không gian robot.

**Quy trình calibration:**
1. Chạy `calib.py`, cửa sổ camera hiện ra
2. Di chuyển robot TCP đến các điểm chuẩn trên bề mặt làm việc
3. Click chuột vào điểm tương ứng trên ảnh camera, nhấn `s` để lưu cặp điểm (pixel, robot XZ)
4. Lặp lại ít nhất 4 điểm, nhấn `q` để kết thúc
5. File tính `H` bằng `cv2.findHomography()` với RANSAC và in ra màn hình
6. Copy ma trận `H` vào `mds_main.py`

**Kết quả:** Ma trận 3×3 `H` được dùng trong `cv2.perspectiveTransform()` để chuyển bất kỳ điểm pixel nào sang tọa độ robot (x, z) tính bằng mét.

---

### `DetectEllipsoid.py` — Phát Hiện Vật Cản Ellipse (Đọc Kỹ)

Module phát hiện vật cản hình ellipse (ống, cầu...) trong frame camera và trả về tọa độ robot.

**Pipeline xử lý ảnh:**

```
Frame BGR
  → Cắt ROI (500,240)→(1500,1040)   [giảm vùng tìm kiếm]
  → Grayscale
  → CLAHE                             [tăng tương phản cục bộ]
  → Gaussian Blur (9×9)               [giảm noise]
  → Adaptive Threshold (BINARY_INV)   [chuyển thành ảnh đen trắng]
  → Morphology OPEN + CLOSE           [xóa nhiễu nhỏ, lấp kín vật]
  → findContours                      [tìm đường viền]
  → Lọc contour:
      • Diện tích ≥ 1500 px²
      • Solidity ≥ 0.6 (độ đặc)
      • Tỷ lệ trục ≤ 3.0
      • Không chạm biên ROI
  → fitEllipse                        [fit ellipse lên contour]
  → perspectiveTransform(H)           [pixel → tọa độ robot (m)]
  → Loại ellipse trùng với link robot [forward kinematics UR3]
```

**Lọc nhiễu do thân robot:**

Hàm `forward_kinematics_ur3(q)` tính vị trí các khớp robot theo DH parameters.  
Hàm `is_robot_obstacle()` kiểm tra nếu tâm ellipse nằm gần link robot (trong bán kính `link_radius`) thì bỏ qua — tránh nhận nhầm thân robot là vật cản.

**Output:** `list of (x_r, z_r, a_m, b_m, ellipse_full)`
- `x_r, z_r` — tọa độ tâm vật cản trong không gian robot (m)
- `a_m, b_m` — bán trục lớn và nhỏ của ellipse (m)
- `ellipse_full` — tuple OpenCV để vẽ lên ảnh

---

### `DetectSquare.py` — Phát Hiện Target Hình Vuông (Đọc Kỹ)

Module phát hiện marker mục tiêu hình vuông (ví dụ: tờ giấy vuông dán trên bề mặt).

**Pipeline xử lý ảnh:**

```
Frame BGR
  → CLAHE → Gaussian Blur (7×7)
  → Adaptive Threshold (BINARY_INV, 31×31)
  → Morphology OPEN + CLOSE (kernel 5×5)
  → findContours
  → Lọc contour:
      • Diện tích: 1000–1500 px²
      • approxPolyDP cho 4 đỉnh
      • Tứ giác lồi
      • Góc vuông (cos < 0.3)
      • Tỷ lệ cạnh 0.8–1.2 (gần vuông)
  → Chọn hình vuông tốt nhất bằng score (ưu tiên vị trí cũ)
  → Smooth vị trí tâm (adaptive EMA) để tránh rung
  → perspectiveTransform(H)    [pixel → tọa độ robot]
```

**Tracking qua frame:**

Biến global `cx_old, cy_old` lưu vị trí frame trước.  
Bộ lọc EMA (Exponential Moving Average) với hệ số `alpha` thích nghi theo tốc độ chuyển động:
- Vật đứng yên (speed < 5): `alpha = 0.8` → tin frame cũ nhiều hơn
- Vật di chuyển nhanh (speed ≥ 20): `alpha = 0.3` → phản ứng nhanh hơn

**Output:** `("square", x_r, z_r, side_m)` hoặc `None` nếu không tìm thấy.

---

### `mds_main.py` — File Chính: Vòng Lặp Điều Khiển (Đọc Sau Cùng)

File tích hợp tất cả module và thực thi thuật toán **MDS (Modulation-based Dynamical Systems)** để điều hướng robot tránh vật cản.

**Khởi tạo:**
- Kết nối robot UR3 qua RTDE (`RTDEReceiveInterface`, `RTDEControlInterface`)
- Mở camera Dahua
- Tạo file log CSV ghi dữ liệu thực nghiệm

**Vòng lặp chính (80 Hz):**

```
1. Đọc frame từ camera
2. detect_square()         → vị trí target (x, z)
3. detect_ellipses(q)      → danh sách vật cản
4. update_obstacle_ids()   → tracking 2 vật cản ổn định nhất (nearest-neighbour)
5. Tính v_nominal          → vector vận tốc về phía target: v = -kc * (x_curr - target)
6. modulatedDS2d()         → biến đổi v qua ma trận M để né vật cản
7. Giới hạn tốc độ         → clamp theo v_max = 0.08 m/s
8. rtde_c.speedL()         → gửi lệnh tốc độ Cartesian cho robot
9. Ghi log CSV
```

**Thuật toán MDS — Các hàm chính:**

`gamma_distance2d(x, obs, axes)` — hàm khoảng cách chuẩn hóa theo ellipse:
- `γ = 1` khi robot đang ở bề mặt vật cản
- `γ > 1` khi robot ở ngoài vật cản
- `γ < 1` khi robot xuyên vào trong (= va chạm)

`gradient_gamma2d()` — gradient của γ, xác định hướng pháp tuyến bề mặt vật cản.

`modulatedDS2d(x, obs_list, axes_list, rho_list, ree)` — xây dựng ma trận biến đổi M:
- Phân tích vận tốc thành thành phần pháp tuyến (bị co lại gần vật) và tiếp tuyến (giữ nguyên hoặc tăng)
- Nhiều vật cản được xử lý bằng cách tổ hợp có trọng số

`check_collision_2d()` — kiểm tra `γ ≤ 1` cho bất kỳ vật cản nào → dừng khẩn cấp.

**Tracking vật cản (`update_obstacle_ids`):**

Giữ nhất quán ID cho tối đa 2 vật cản qua các frame bằng nearest-neighbour.  
Nếu mất dấu quá `MISS_LIMIT = 5` frame liên tiếp thì xóa vật cản đó khỏi danh sách.

**Các thông số quan trọng:**

| Tham số | Giá trị | Ý nghĩa |
|---------|---------|---------|
| `kc` | 0.5 | Hệ số gain về phía target |
| `dt` | 0.0125 s | Chu kỳ điều khiển (80 Hz) |
| `v_max` | 0.08 m/s | Tốc độ tối đa |
| `safety_margin` | 0.03 m | Vùng đệm thêm quanh vật cản |
| `rho_val` | 0.001 | Tham số độ dốc biến đổi MDS |
| `ree` | 0.03 | Vùng ảnh hưởng hiệu dụng |

---

## 5. Điều Kiện Môi Trường

- Python 3.x
- OpenCV (`cv2`)
- NumPy
- `ur_rtde` (giao tiếp robot UR3)
- SDK Dahua Huaray (`MVSDK` DLL/SO)
- Camera kết nối qua USB hoặc GigE
- Robot UR3 kết nối qua Ethernet (`169.254.200.99`)

---

## 6. Chạy Dự Án

```bash
# Bước 1 (chỉ chạy một lần): Calibration camera–robot
python calib.py
# → Copy ma trận H in ra vào mds_main.py

# Bước 2: Chạy hệ thống chính
python mds_main.py
# → Nhấn 'q' để dừng
```

Log dữ liệu được lưu tự động vào thư mục `logs/` dưới dạng CSV.
