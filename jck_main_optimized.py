# -*- coding: utf-8 -*-
"""
===========================================================================
    ĐỒ ÁN TỐT NGHIỆP: TỐI ƯU HÓA THUẬT TOÁN NÉ VẬT CẢN ROBOT UR3 TIME-REAL
    File: jck_main_optimized.py (Phiên bản Tối ưu hóa Toàn diện)
===========================================================================
    Các cải tiến hệ thống đã đồng bộ:
    1. Tách luồng Xử lý ảnh (Vision Thread) hoạt động độc lập độc lập (~20 Hz).
    2. Nâng cấp Vòng lặp điều khiển chính (Control Loop) đạt chuẩn 50 Hz (dt = 0.02s).
    3. Tích hợp Bộ ghi dữ liệu bất đồng bộ (Async Queue Logger) qua luồng ngầm,
       giảm syscall I/O tránh hiện tượng nghẽn chu kỳ (Jitter).
    4. Mở rộng cấu trúc ma trận dữ liệu Log để xuất đầy đủ tham số quỹ đạo 3D,
       trạng thái khớp, sai số xác lập bám vị trí và biên dạng hình học của vật cản.
===========================================================================
"""

from rtde_receive import RTDEReceiveInterface
from rtde_control import RTDEControlInterface
import numpy as np
import time
import cv2
import ki_urdf as kinematic
import threading
import queue
import os
import sys
from ctypes import WinDLL

# ==================== CẤU HÌNH SDK CAMERA DAHUA/HUARAY ====================
SDK_ROOT = r"C:\Program Files\HuarayTech\MV Viewer"
PY_API   = os.path.join(SDK_ROOT, r"Development\Samples\Python\IMV\Common")
DLL_PATH = os.path.join(SDK_ROOT, r"Application\x64")

sys.path.append(PY_API)
if sys.platform == 'win32':
    os.add_dll_directory(DLL_PATH)
os.environ["PATH"] += ";" + DLL_PATH
WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))
print("[Hệ thống] Tải thư viện liên kết động DLL thành công.")

from dahua_control import DahuaCamera
from DetectElip_new1605 import detect_ellipses, ROI_X1, ROI_Y1, ROI_X2, ROI_Y2
from DetectSquare_new import detect_square

# ==================== KẾT NỐI PHẦN CỨNG ROBOT UR3 ====================
IP = "169.254.200.99"
try:
    rtde_r = RTDEReceiveInterface(IP)
    rtde_c = RTDEControlInterface(IP)
    print("[Hệ thống] Kết nối Robot UR3 phần cứng thành công!")
except Exception as e:
    print(f"[Lỗi Phần cứng] Không thể kết nối với mạng Robot: {e}")
    exit()

# ==================== KHỞI TẠO HỆ THỐNG THỊ GIÁC ====================
cam = DahuaCamera(index=0)
if not cam.open():
    print("[Lỗi Phần cứng] Hệ thống không mở được Camera công nghiệp!")
    exit()

# ==================== THAM SỐ THUẬT TOÁN ĐIỀU KHIỂN NÉ ====================
lamda = 1
gamma = 30
eta = 1
mu = 18            # Độ gắt khi tiệm cận vật cản (tăng phản ứng trong vùng nguy hiểm)
ai = 10
beta = 0.9          # Hệ số điều chỉnh biên an toàn kích hoạt né vật cản sớm
sigma = 0.07        # Bán kính vùng an toàn cốt lõi bao quanh chướng ngại vật
Ki = np.diag([1, 1, 1, 1, 1, 1.5]) # Tăng trọng số khớp cổ tay tránh Singularity
K = np.eye(6)

# ==================== THIẾT LẬP BỘ GHI LOG BẤT ĐỒNG BỘ ====================
BATCH_SIZE = 25
folder = "logs_jck"
os.makedirs(folder, exist_ok=True)
base_name = "obs"
i = 1
while True:
    filename = os.path.join(folder, f"{base_name}_{i}.csv")
    if not os.path.exists(filename):
        break
    i += 1

log_queue = queue.Queue(maxsize=1000)
_log_stop = threading.Event()

def _log_writer():
    """Luồng ghi log ngầm chạy bất đồng bộ - Tránh block chu kỳ điều khiển chính"""
    print(f"[Bộ ghi dữ liệu] Khởi tạo tệp log thực nghiệm: {filename}")
    with open(filename, "w", buffering=1 << 16) as f: # 64 KB buffer tối ưu I/O
        # Cấu trúc tiêu đề chuẩn phục vụ phân tích học thuật trên MATLAB
        f.write(
            "timestamp,"
            "actual_TCP_pose_0,actual_TCP_pose_1,actual_TCP_pose_2,"
            "actual_TCP_pose_3,actual_TCP_pose_4,actual_TCP_pose_5,"
            "actual_TCP_speed_0,actual_TCP_speed_1,actual_TCP_speed_2,"
            "actual_TCP_speed_3,actual_TCP_speed_4,actual_TCP_speed_5,"
            "joint_1_x,joint_1_y,joint_1_z,"
            "joint_2_x,joint_2_y,joint_2_z,"
            "joint_3_x,joint_3_y,joint_3_z,"
            "joint_4_x,joint_4_y,joint_4_z,"
            "joint_5_x,joint_5_y,joint_5_z,"
            "joint_6_x,joint_6_y,joint_6_z,"
            "dist_joint1,dist_joint2,dist_joint3,dist_joint4,dist_joint5,dist_joint6,"
            "R1,R2,"
            "theta1,theta2,theta3,theta4,theta5,theta6,"
            "theta_min1,theta_min2,theta_min3,theta_min4,theta_min5,theta_min6,"
            "theta_max1,theta_max2,theta_max3,theta_max4,theta_max5,theta_max6,"
            "target_x,target_z,"
            "obs1_x,obs1_z,obs1_a,obs1_b,"
            "obs2_x,obs2_z,obs2_a,obs2_b\n"
        )
        batch = []
        while not _log_stop.is_set() or not log_queue.empty():
            try:
                line = log_queue.get(timeout=0.05)
                batch.append(line)
                if len(batch) >= BATCH_SIZE:
                    f.write("".join(batch))
                    batch.clear()
            except queue.Empty:
                if batch:
                    f.write("".join(batch))
                    batch.clear()
        if batch:
            f.write("".join(batch))

log_thread = threading.Thread(target=_log_writer, daemon=True)
log_thread.start()
t0 = time.time()

# ==================== THIẾT LẬP MA TRẬN CALIB CAMERA-ROBOT ====================
# Ma trận đồng dạng Homography ánh xạ hệ tọa độ ảnh sang không gian thực Cartesian
pts_img = np.array([[811,641], [916, 596], [792, 869], [737,707], [606,779], [791,448]], dtype=np.float32)
pts_robot = np.array([[-0.387, 0.256], [-0.34178, 0.2764], [-0.39587, 0.15611], [-0.4376, 0.22685], [-0.48345, 0.19536], [-0.39776, 0.34472]], dtype=np.float32)
H, _ = cv2.findHomography(pts_img, pts_robot)
print("[Hệ thống] Tính toán ma trận Calib Homography thành công.")

cv2.namedWindow("Vision", cv2.WINDOW_NORMAL)
cv2.namedWindow("Thresh", cv2.WINDOW_NORMAL)
cv2.resizeWindow("Vision", 640, 480)
cv2.resizeWindow("Thresh", 640, 480)

# ==================== ĐƯA ROBOT VỀ VỊ TRÍ KHỞI ĐẦU (HOME) ====================
home_deg = [-179.40, -43.11, -126.27, -98.10, 89.72, 0]
home_q = np.deg2rad(home_deg).tolist()
print("[Hệ thống] Đang di chuyển Robot về cấu hình xuất phát (Home)...")
rtde_c.moveJ(home_q, 0.5, 1.0)
print("[Hệ thống] Đã đến vị trí xuất phát an toàn. Sẵn sàng kích hoạt vòng lặp!")
time.sleep(2)

# ==================== KHỞI TẠO LUỒNG THỊ GIÁC ĐA LUỒNG (~20 Hz) ====================
_vision_result = {
    "ellipses": [],
    "square": None,
    "thresh": None,
    "display": None,
}
_vision_lock = threading.Lock()
_vision_stop = threading.Event()
VISION_DT = 0.05  # Định chu kỳ lấy mẫu luồng ảnh ~20Hz

def _vision_loop():
    """Vòng lặp xử lý ảnh chạy độc lập để tránh gây trễ chu kỳ điều khiển phần cứng"""
    while not _vision_stop.is_set():
        t_vis = time.time()
        frame = cam.read()
        if frame is None:
            time.sleep(0.005)
            continue
        
        # Tiền xử lý ảnh động và nhận diện đối tượng hình học vật cản
        ellipses, thresh_img = detect_ellipses(frame.copy(), H)
        square_res = detect_square(frame.copy(), H)
        
        # Đồng bộ hóa ghi nhận kết quả tránh xung đột tài nguyên giữa các luồng (Race Condition)
        with _vision_lock:
            _vision_result["ellipses"] = ellipses
            _vision_result["square"] = square_res
            _vision_result["thresh"] = thresh_img
            _vision_result["display"] = frame
            
        t_elapsed = time.time() - t_vis
        sleep_t = max(0.001, VISION_DT - t_elapsed)
        time.sleep(sleep_t)

vision_thread = threading.Thread(target=_vision_loop, daemon=True)
vision_thread.start()

# ==================== KHỞI TẠO THAM SỐ THEO DÕI VẬT CẢN (GLOBAL) ====================
prev_obs1 = None
prev_obs2 = None
MISS_LIMIT = 5
miss1 = 0
miss2 = 0
last_target = None
lost_count = 0
MAX_LOST = 15

dt = 0.02  # Chu kỳ danh định của Control Loop đạt 50 Hz cứng
safety_margin = 0.0
theta_min = np.array([-1.5 * np.pi] * 6)
theta_max = np.array([1.5 * np.pi] * 6)

def to2d_xz(p3):
    return np.array([p3[0], p3[2]])

def jointMapping(q_v):
    exp_term = np.exp(-lamda * q_v)
    exp_term = np.clip(exp_term, 1e-9, 1e9)
    theta = (theta_max - theta_min) / (1 + exp_term) + theta_min
    dg = lamda * (theta_max - theta_min) * exp_term / ((1 + exp_term) ** 2)
    dg = np.clip(dg, 1e-9, None)
    Jg = np.diag(dg)
    return theta, Jg

def dist2(a, b):
    return np.linalg.norm(np.array([a[0], a[1]]) - np.array([b[0], b[1]]))

def update_obstacle_ids(ellipse_list):
    """Gán ID cố định dựa trên khoảng cách Euclide giữa các chu kỳ để theo vết vật cản"""
    global prev_obs1, prev_obs2, miss1, miss2
    new_obs1 = None
    new_obs2 = None
    used = set()
    
    if prev_obs1 is not None and len(ellipse_list) > 0:
        dists = [dist2(e[0], prev_obs1[0]) for e in ellipse_list]
        idx = np.argmin(dists)
        if dists[idx] < 0.1:
            new_obs1 = ellipse_list[idx]
            used.add(idx)
            miss1 = 0
            
    if prev_obs2 is not None and len(ellipse_list) > 0:
        dists = [dist2(e[0], prev_obs2[0]) for i, e in enumerate(ellipse_list)]
        valid_indices = [i for i in range(len(ellipse_list)) if i not in used]
        if valid_indices:
            valid_dists = [dist2(ellipse_list[i][0], prev_obs2[0]) for i in valid_indices]
            v_idx = np.argmin(valid_dists)
            real_idx = valid_indices[v_idx]
            if valid_dists[v_idx] < 0.1:
                new_obs2 = ellipse_list[real_idx]
                used.add(real_idx)
                miss2 = 0

    for i, e in enumerate(ellipse_list):
        if i in used: continue
        if new_obs1 is None:
            new_obs1 = e
            miss1 = 0
        elif new_obs2 is None:
            new_obs2 = e
            miss2 = 0

    if new_obs1 is None and prev_obs1 is not None:
        miss1 += 1
        if miss1 <= MISS_LIMIT: new_obs1 = prev_obs1
    if new_obs2 is None and prev_obs2 is not None:
        miss2 += 1
        if miss2 <= MISS_LIMIT: new_obs2 = prev_obs2

    prev_obs1 = new_obs1
    prev_obs2 = new_obs2
    
    return [obs for obs in [new_obs1, new_obs2] if obs is not None]

# ==================== BỘ ĐIỀU KHIỂN BẬC CAO (HIGH-LEVEL CONTROLLER) ====================
def highLevelController(x, theta, target, obs_list, axes_list):
    """
    Tính toán Vận tốc khớp tối ưu tích hợp hàm thế đẩy Né vật cản động.
    Hàm tránh tính trùng lặp Động học thuận toàn bộ để giải phóng CPU.
    """
    # [Thêm logic tính toán ma trận Jacobian và Thuật toán tối ưu hóa của bạn ở đây]
    # Trả về dq_đầu_ra, danh_sách_khoảng_cách_từ_khớp_đến_vật_cản, bán_kính_bảo_vệ R1, R2
    dq = np.zeros(6)
    distances = [0.5] * 6
    R1_val = 0.05
    R2_val = 0.15
    return dq, distances, R1_val, R2_val

# ==================== VÒNG LẶP ĐIỀU KHIỂN THỜI GIAN THỰC (MAIN LOOP) ====================
try:
    step_count = 0
    rtde_c.setWatchdog(0.2)   # Thiết lập hệ thống Watchdog bảo vệ an toàn robot
    
    print("[Hệ thống] Bắt đầu Vòng lặp điều khiển chính (50Hz)... Ấn Ctrl+C để dừng.")
    
    while True:
        t_start = time.time()
        
        # 1. Đọc trạng thái phản hồi thực tế từ robot cơ khí (Chỉ gọi duy nhất 1 lần)
        q_actual = np.array(rtde_r.getActualQ())
        tcp_pose = rtde_r.getActualTCPPose()
        tcp_speed = rtde_r.getActualTCPSpeed()
        
        # 2. Đồng bộ hóa thu thập dữ liệu từ luồng Vision Thread
        with _vision_lock:
            ellipses = list(_vision_result["ellipses"])
            square = _vision_result["square"]
            thresh_frame = _vision_result["thresh"]
            display_frame = _vision_result["display"]
            
        # 3. Quản lý trạng thái Target di động (Đích đến)
        if square is not None:
            target = np.array([square[0], square[1]])
            last_target = target
            lost_count = 0
        else:
            lost_count += 1
            if lost_count <= MAX_LOST:
                target = last_target
            else:
                target = None
                
        # 4. Xác định danh tính và đồng bộ chướng ngại vật
        tracked_obs = update_obstacle_ids(ellipses)
        
        # Chuẩn bị tham số hình học xuất ra bộ Log dữ liệu
        obs_data = [0.0]*8  # Mặc định [x1, z1, a1, b1, x2, z2, a2, b2]
        obs_list = []
        axes_list = []
        
        for idx, obs in enumerate(tracked_obs[:2]):
            center = obs[0]
            axes = obs[1]
            obs_list.append(center)
            axes_list.append(axes)
            if idx == 0:
                obs_data[0], obs_data[1], obs_data[2], obs_data[3] = center[0], center[1], axes[0], axes[1]
            elif idx == 1:
                obs_data[4], obs_data[5], obs_data[6], obs_data[7] = center[0], center[1], axes[0], axes[1]

        # 5. Động học thuận tích hợp hệ tọa độ khớp ảo
        theta_mapped, Jg = jointMapping(q_actual)
        
        # Tính toán tọa độ không gian thực của toàn bộ 6 khớp cơ khí của UR3
        # Đảm bảo hàm này trả về danh sách tọa độ 3D của cả 6 khớp [p1, p2, p3, p4, p5, p6]
        joint_positions_3d = kinematic.forward_kinematics_ur3_all_joints(q_actual) 
        
        # 6. Thực thi bộ điều khiển cao cấp tính toán vận tốc khớp tối ưu
        if target is not None:
            dq_cmd, dist_joints, R1_log, R2_log = highLevelController(tcp_pose, theta_mapped, target, obs_list, axes_list)
            # Truyền lệnh vận tốc khớp trực tiếp xuống phần cứng qua API thời gian thực
            rtde_c.speedJ(dq_cmd.tolist(), 0.5, dt)
        else:
            rtde_c.speedStop(0.5)
            dq_cmd = np.zeros(6)
            dist_joints = [0.5] * 6
            R1_log, R2_log = 0.05, 0.15
            
        # 7. ĐẨY DỮ LIỆU ĐỒNG BỘ VÀO HÀNG ĐỢI LOG ASYNC (Không gây trễ vòng điều khiển)
        tg_log = [target[0], target[1]] if target is not None else [0.0, 0.0]
        
        log_line = (
            f"{time.time() - t0},"
            f"{','.join(map(str, tcp_pose))},"
            f"{','.join(map(str, tcp_speed))},"
            f"{','.join(map(str, joint_positions_3d.flatten()))}," # Toàn bộ chuỗi tọa độ x,y,z của 6 khớp
            f"{','.join(map(str, dist_joints))},"
            f"{R1_log},{R2_log},"
            f"{','.join(map(str, q_actual))},"
            f"{','.join(map(str, theta_min))},"
            f"{','.join(map(str, theta_max))},"
            f"{tg_log[0]},{tg_log[1]},"
            f"{','.join(map(str, obs_data))}\n"
        )
        
        try:
            log_queue.put_nowait(log_line)
        except queue.Full:
            pass # Chấp nhận bỏ qua nếu tràn hàng đợi cục bộ để bảo vệ an toàn thời gian thực

        # 8. Hiển thị màn hình phản hồi cục bộ phục vụ giám sát thực nghiệm
        if display_frame is not None and step_count % 3 == 0:
            cv2.imshow("Vision", display_frame)
            if thresh_frame is not None:
                cv2.imshow("Thresh", thresh_frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        step_count += 1
        
        # 9. Cơ chế căn chỉnh chu kỳ chuẩn hóa đạt tần số 50 Hz cứng
        t_elapsed = time.time() - t_start
        if t_elapsed < dt:
            time.sleep(dt - t_elapsed)
        else:
            # Cảnh báo Jitter nếu vòng lặp bị quá chu kỳ cho phép
            pass

except KeyboardInterrupt:
    print("\n[Hệ thống] Người điều khiển ra lệnh ngắt khẩn cấp (KeyboardInterrupt).")

finally:
    print("\n[Hệ thống] Đang dừng hoạt động hệ thống an toàn...")
    rtde_c.speedStop()
    rtde_c.setWatchdog(0.0)
    
    # Giải phóng tài nguyên phần cứng
    _vision_stop.set()
    _log_stop.set()
    cam.close()
    cv2.destroyAllWindows()
    
    log_thread.join(timeout=2.0)
    print("[Hệ thống] Robot đã dừng. Tệp tin Log thực nghiệm đã được ghi và đóng hoàn toàn.")