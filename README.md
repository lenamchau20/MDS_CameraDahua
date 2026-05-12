# Robot Vision — Hướng Dẫn Đọc Dự Án

Dự án điều khiển robot UR3 tránh vật cản theo thời gian thực bằng camera Dahua.  
Hệ thống hỗ trợ **hai thuật toán tránh vật cản độc lập**:
- **MDS** (Modulation-based Dynamical Systems) — điều khiển tốc độ Cartesian trong không gian XZ
- **JCK** (Joint-Constrained Kinematic Obstacle Avoidance Algorithm) — thuật toán động học tránh vật cản có ràng buộc khớp

---
## 0. Cài đặt thư viện

- Cài thư viện rtde theo link
 https://pypi.org/project/ur-rtde/
 (Hướng dẫn các hàm sử dụng https://sdurobotics.gitlab.io/ur_rtde/)
- Tải Software Machine Vision MVviewer Client Ver 2.6.1(Windows) cho Camera theo link
 https://www.irayple.com/en/serviceSupport/downloadCenter/18?p=17#:~:text=*%20Algorithm%20Platform.%20*%20Software.%20*%20Documentation
- Setup và git clone source vào C:\Program Files\HuarayTech\MV Viewer\Development\Samples\Python\IMV\opencv_byGetFrame

## 1. Cấu Trúc Thư Mục

```
project/
│
├── mds_main.py          # Thuật toán MDS — vòng lặp điều khiển chính
├── jck_main.py          # Thuật toán JCK — vòng lặp điều khiển chính
├── ki_urdf.py           # Kinematics: tính Jacobian + vị trí joint
│
├── DetectEllipsoid.py   # Module phát hiện vật cản hình ellipse (dùng chung)
├── DetectSquare.py      # Module phát hiện target hình vuông (dùng chung)
├── dahua_control.py     # Wrapper điều khiển camera Dahua (dùng chung)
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
dahua_control.py  →  DahuaCamera (thread đọc frame liên tục)
        ↓
        ↓ frame (numpy BGR)
        ↓
        ├─→ DetectEllipsoid.py   →  (x, z, a, b) vật cản ellipse
        └─→ DetectSquare.py      →  (x, z, cạnh) target hình vuông
                    ↓
        ┌───────────┴────────────┐
        ↓                        ↓
  mds_main.py              jck_main.py
  (speedL — Cartesian)     (speedJ — Joint)
        ↑                        ↑
  calib.py (ma trận H)    ki_urdf.py (Jacobian)
        ↓                        ↓
   Robot UR3 (RTDE)        Robot UR3 (RTDE)
```

---

## 3. Chạy Dự Án

```bash
# Bước 1 (chỉ chạy một lần): Calibration camera–robot
python calib.py
# → Copy ma trận H in ra vào mds_main.py hoặc jck_main.py

# Bước 2A: Chạy thuật toán MDS
python mds_main.py

# Bước 2B: Chạy thuật toán jck
python jck_main.py

# → Nhấn 'q' để dừng chương trình
```

Log dữ liệu tự động lưu vào logs và chạy file Graph_Video.m để vẽ

---

## 4. Quy Trình Đọc Hiểu (Gợi Ý Thứ Tự)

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

**Bước 5 — Thuật toán điều khiển **  
`mds_main.py` → thuật toán MDS (đơn giản hơn, không gian Cartesian)  
`ki_urdf.py` → kinematics phục vụ jck (đọc trước `jck_main.py`)  
`jck_main.py` → thuật toán jck (phức tạp hơn, không gian khớp)

---

## 5. Giải Thích Từng File

---

### `MVSDK/IMVDefines.py` — Định Nghĩa SDK (Cơ Bản)

File định nghĩa tất cả hằng số, enum và struct dùng trong SDK camera Dahua,
viết bằng `ctypes` để ánh xạ sang kiểu dữ liệu C.

Các thành phần chính:
- `IMV_OK = 0` — mã trả về khi thành công
- `IMV_EInterfaceType` — enum loại interface kết nối (USB, GigE...)
- `IMV_Frame` — struct chứa dữ liệu một frame ảnh thô từ camera
- `IMV_PixelConvertParam` — struct tham số chuyển đổi định dạng pixel
- `IMV_DeviceList` — struct danh sách thiết bị tìm thấy

> Không cần đọc kỹ. Chỉ cần biết: nó cung cấp "từ điển kiểu dữ liệu" cho `IMVApi.py`.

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

### `dahua_control.py` — Điều Khiển Camera

File tạo class `DahuaCamera` bọc ngoài `MvCamera`, đơn giản hóa việc sử dụng camera.

**Cơ chế hoạt động:**

Khi gọi `cam.open()`, camera được khởi tạo và một **thread nền** (`_update_frame`) chạy song song.
Thread này liên tục lấy frame, chuyển sang numpy array BGR, lưu vào `self.frame_data`.
`threading.Lock` tránh xung đột giữa thread camera (ghi) và vòng lặp chính (đọc).

**API sử dụng:**
```python
cam = DahuaCamera(index=0)
cam.open()           # khởi động camera + thread nền
frame = cam.read()   # lấy frame mới nhất (numpy array H×W×3 BGR)
cam.close()          # dừng camera an toàn
```

---

### `calib.py` — Hiệu Chỉnh Camera–Robot (Chạy Một Lần)

Tính **ma trận homography H** — ánh xạ từ tọa độ pixel sang tọa độ thực (m) của robot.

**Quy trình:**
1. Chạy `calib.py`, cửa sổ camera hiện ra
2. Di chuyển robot TCP đến điểm chuẩn trên bề mặt làm việc
3. Click chuột vào điểm tương ứng trên ảnh, nhấn `s` để lưu cặp điểm (pixel ↔ robot XZ)
4. Lặp lại ít nhất 4 điểm, nhấn `q` để kết thúc
5. Ma trận `H` được tính bằng `cv2.findHomography()` với RANSAC và in ra terminal
6. Copy `H` vào `mds_main.py` hoặc cập nhật `pts_img` / `pts_robot` trong `jck_main.py`

> Lưu ý: `jck_main.py` tính `H` trực tiếp từ các điểm hard-code trong file thay vì đọc từ `calib.py`.
> Khi thay đổi setup vật lý, cần cập nhật cả `pts_img` và `pts_robot` trong `jck_main.py`.

---

### `DetectEllipsoid.py` — Phát Hiện Vật Cản Ellipse (Đọc Kỹ)

Module phát hiện vật cản hình ellipse và trả về tọa độ + kích thước trong không gian robot.
Được dùng chung bởi cả `mds_main.py` và `jck_main.py`.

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

### `DetectSquare.py` — Phát Hiện Target Hình Vuông

Module phát hiện marker mục tiêu hình vuông. Được dùng chung bởi cả hai thuật toán.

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

### `ki_urdf.py` — Kinematics Cho Thuật Toán JCK   

File tính toán vị trí các khớp và Jacobian của robot UR3 bằng `roboticstoolbox`.
**Chỉ được dùng bởi `jck_main.py`**, không liên quan đến MDS.

**Hàm chính: `JointKinematics(q)`**

Input: vector góc khớp `q` (6 phần tử, radian)

Output:
- `p` (3×6) — vị trí XYZ của 6 khớp trong frame base
- `Jp` (3×6×6) — Jacobian tịnh tiến tại từng khớp
- `T06` (4×4) — ma trận transform từ base đến TCP
- `z` (3×6) — trục Z của từng khớp

**Cách hoạt động:**

Khởi tạo model UR3 chuẩn bằng `rtb.models.DH.UR3()`. Với mỗi khớp `i`, hàm:
1. Lấy trục Z của khớp **trước** khi nhân transform (quan trọng để Jacobian đúng)
2. Tính transform `A_i` tại góc `q[i]` và nhân vào chuỗi `T`
3. Lấy vị trí khớp từ `T.t`
4. Tính Jacobian tịnh tiến tại khớp `i` bằng `robot.jacob0()`

> Nếu frame robot thực tế khác với frame mô hình, uncomment dòng
> `robot.base = sm.SE3.Rz(np.pi)` và điều chỉnh góc xoay cho phù hợp.

---

### `mds_main.py` — Thuật Toán MDS (Modulation-based Dynamical Systems)

Điều khiển robot trong **không gian Cartesian (XZ)** bằng cách biến đổi trường vận tốc qua ma trận điều biến M.

**Vòng lặp chính (80 Hz, dt = 0.0125s):**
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

**Các hàm MDS chính:**

`gamma_distance2d(x, obs, axes)` — khoảng cách chuẩn hóa theo ellipse:
- `γ = 1`: robot ở bề mặt vật cản
- `γ > 1`: robot ở ngoài (an toàn)
- `γ < 1`: robot xuyên vào trong (va chạm)

`gradient_gamma2d()` — hướng pháp tuyến bề mặt vật cản.

`modulatedDS2d(x, obs_list, axes_list, rho_list, ree)` — xây dựng ma trận biến đổi M:
- Phân tích vận tốc thành thành phần pháp tuyến (bị co lại gần vật) và tiếp tuyến (giữ nguyên hoặc tăng)
- Nhiều vật cản được xử lý bằng cách tổ hợp có trọng số

`check_collision_2d()` — kiểm tra `γ ≤ 1` → dừng khẩn cấp.

**Tracking vật cản (`update_obstacle_ids`):**

Giữ nhất quán ID cho tối đa 2 vật cản qua các frame bằng nearest-neighbour.  
Nếu mất dấu quá `MISS_LIMIT = 5` frame liên tiếp thì xóa vật cản đó khỏi danh sách.

**Tham số quan trọng:**

| Tham số | Giá trị | Ý nghĩa |
|---------|---------|---------|
| `kc` | 0.5 | Gain hướng về target |
| `dt` | 0.0125 s | Chu kỳ điều khiển (80 Hz) |
| `v_max` | 0.08 m/s | Tốc độ Cartesian tối đa |
| `safety_margin` | 0.03 m | Vùng đệm quanh vật cản |
| `rho_val` | 0.001 | Độ dốc biến đổi MDS |
| `ree` | 0.03 | Vùng ảnh hưởng hiệu dụng |

---

### `jck_main.py` — Thuật Toán JCK (Joint-Constrained Kinematic)

Điều khiển robot trong **không gian khớp (joint space)** bằng bài toán tối ưu có ràng buộc,
sử dụng Jacobian để ánh xạ giữa không gian Cartesian và không gian khớp.

**So sánh với MDS:**

| | MDS | jck |
|--|-----|-----|
| Không gian điều khiển | Cartesian XZ | Joint space (6 khớp) |
| Lệnh gửi robot | `speedL` (m/s) | `speedJ` (rad/s) |
| Kinematics cần | FK đơn giản (DH tự viết) | Jacobian đầy đủ (`ki_urdf.py`) |
| Xử lý giới hạn khớp | Không | Có (joint mapping sigmoid) |
| Tần số điều khiển | 80 Hz | 125 Hz |

**Vòng lặp chính (125 Hz, dt = 0.008s):**
```
1. Đọc frame → detect_square() + detect_ellipses(q)
2. update_obstacle_ids()      → tracking tối đa 2 vật cản
3. highLevelController()      → tính theta_dot (tốc độ khớp)
4. theta_dot = v_max * tanh(theta_dot / v_max)   với v_max = 0.3 rad/s
5. rtde_c.speedJ(theta_dot)   → gửi lệnh tốc độ khớp
```

**Hàm `highLevelController(x, theta, target, obs_list, axes_list)`:**

```
1. jointMapping(theta)
   → Ánh xạ góc khớp thực sang "virtual joint" q_v bằng hàm sigmoid
   → Ngăn q_v tràn ra ngoài giới hạn khớp [theta_min, theta_max]
   → Trả về Jg = Jacobian của ánh xạ sigmoid (ma trận đường chéo)

2. Sai số vị trí (2D trong mặt phẳng XZ):
   e = [x_curr_X, x_curr_Z] - [target_X, target_Z]

3. Jacobian tịnh tiến tại TCP (chỉ hàng X và Z):
   Jv = Jp[[0,2], :, 5]   ← từ ki_urdf.JointKinematics()

4. Xây ràng buộc điều khiển:
   A_task = γ * e @ Jv          ← kéo về target
   A_obs  = Σ(aii * di * dist_vec @ Jvi)   ← đẩy khỏi vật cản
   A = A_task - A_obs

5. Giải bài toán tối ưu:
   Aplus = A^T / (A*A^T + ε)   ← pseudo-inverse
   rhs = -η*A^T - Aplus*B
   qdot_virtual = K @ pinv(Jg) @ rhs

6. Cố định 3 khớp để giữ chuyển động 2D:
   qdot_virtual[0] = 0   ← base không xoay
   qdot_virtual[4] = 0   ← wrist2 cố định
   qdot_virtual[5] = 0   ← wrist3 cố định

7. Chuyển ngược sang tốc độ khớp thực:
   theta_dot = Jg @ qdot_virtual
```

**Hàm lực đẩy vật cản:**

Mỗi vật cản có hai vùng: `R1` (bán kính thực) và `R2 = 1.5*R1` (vùng cảnh báo).
Lực đẩy `d_i = exp(-(dist² - R1²)/σ)` tăng mạnh khi robot tiến gần `R1`.
Hệ số `aii` dùng sigmoid của `d_i` để lực đẩy mượt và có giới hạn (không vô hạn).
Khi `dist < R1`: in cảnh báo `COLLISION!`. Khi `dist < 1.5*R1`: in `NEAR OBSTACLE`.

**Tham số quan trọng:**

| Tham số | Giá trị | Ý nghĩa |
|---------|---------|---------|
| `dt` | 0.008 s | Chu kỳ điều khiển (125 Hz) |
| `gamma` | 15 | Gain hướng về target |
| `eta` | 1 | Hệ số tốc độ hội tụ |
| `mu` | 8 | Độ dốc sigmoid vật cản |
| `ai` | 10 | Biên độ lực đẩy tối đa |
| `sigma` | 0.1 | Độ rộng vùng ảnh hưởng |
| `beta` | 0.9 | Ngưỡng kích hoạt né vật cản |
| `Ki` | diag(1,1,1,1,1,3) | Trọng số từng khớp |
| `lamda` | 1 | Độ dốc sigmoid joint mapping |

---

## 6. Điều Kiện Môi Trường

- Python 3.x
- OpenCV (`cv2`)
- NumPy
- `ur_rtde` — giao tiếp RTDE với robot UR3
- `roboticstoolbox-python` — kinematics cho jck
- `spatialmath-python` — phụ thuộc của roboticstoolbox
- SDK Dahua Huaray (`MVSDK` DLL/SO)
- Camera kết nối qua USB hoặc GigE
- Robot UR3 kết nối qua Ethernet (`169.254.200.99`)

```bash
pip install opencv-python numpy ur-rtde roboticstoolbox-python spatialmath-python
```


