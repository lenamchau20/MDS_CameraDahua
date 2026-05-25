# -- coding: utf-8 --
# ============================================================
#  jck_main_optimized.py
#  Các thay đổi so với bản gốc:
#   1. getActualQ()      → gọi 1 lần / vòng (bỏ lần 2 ở line 428)
#   2. JointKinematics() → gọi 1 lần (controller trả thêm p)
#   3. log_f.write()     → gọi 1 lần (bỏ lần ghi sai ở line 451)
#   4. Vision tách ra thread riêng ~20 Hz
#   5. Control loop tăng lên 50 Hz (dt = 0.02)
#   6. Log async qua queue + background writer thread
# ============================================================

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

# ===== SDK ROOT =====
SDK_ROOT = r"C:\Program Files\HuarayTech\MV Viewer"
PY_API   = os.path.join(SDK_ROOT, r"Development\Samples\Python\IMV\Common")
DLL_PATH = os.path.join(SDK_ROOT, r"Application\x64")

sys.path.append(PY_API)
os.add_dll_directory(DLL_PATH)
os.environ["PATH"] += ";" + DLL_PATH
WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))
print("DLL OK")

from dahua_control import DahuaCamera
from DetectElip_new1605 import detect_ellipses, ROI_X1, ROI_Y1, ROI_X2, ROI_Y2
from DetectSquare_new import detect_square

IP = "169.254.200.99"

try:
    rtde_r = RTDEReceiveInterface(IP)
    rtde_c = RTDEControlInterface(IP)
    print("Kết nối Robot thành công!")
except Exception as e:
    print(f"Lỗi kết nối Robot: {e}")
    exit()

# ================= CAMERA =================
cam = DahuaCamera(index=0)
if not cam.open():
    print("Không mở được camera!")
    exit()
# ===== CONTROL PARAM =====
lamda = 1
gamma = 30
eta   = 1
mu    = 18 #độ gắt khi gần obstacle: tăng mu để tăng aii khi d_i > alpha, làm robot phản ứng mạnh hơn khi ở vùng nguy hiểm
ai    = 10
beta  = 0.9 #q tăng beta để giảm alpha thì né sớm hơn
sigma = 0.07 # giảm sigma để gần obs mới né hơn
Ki    = np.diag([1,1,1,1,1,1])  # tăng trọng số cho khớp 6 (cổ tay) để tránh va chạm
K     = np.eye(6)

# ================= LOG ASYNC =================
# Dùng queue + background writer: main loop chỉ put() không blocking
# Writer thread gom từng BATCH_SIZE dòng rồi mới gọi write() 1 lần
# → giảm syscall I/O từ ~50/s xuống còn ~2–3/s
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

log_queue = queue.Queue(maxsize=500)   # buffer tối đa 500 dòng
_log_stop = threading.Event()

def _log_writer():
    """Thread ghi log ngầm — gom batch rồi flush 1 lần."""
    with open(filename, "w", buffering=1 << 16) as f:   # 64 KB write buffer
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
                if batch:                  # flush phần còn lại khi queue trống
                    f.write("".join(batch))
                    batch.clear()
        if batch:
            f.write("".join(batch))

log_thread = threading.Thread(target=_log_writer, daemon=True)
log_thread.start()
t0 = time.time()

# ================= CALIB =================
pts_img = np.array([[811,641], [916, 596], [792, 869],
                     [737,707], [606,779], [791,448]],
                     dtype=np.float32)
pts_robot = np.array([[-0.387, 0.256], [-0.34178, 0.2764], [-0.39587, 0.15611],
                      [-0.4376, 0.22685], [-0.48345, 0.19536], [-0.39776, 0.34472]],
                      dtype=np.float32)
H, _ = cv2.findHomography(pts_img, pts_robot)
print("Running")
cv2.namedWindow("Vision", cv2.WINDOW_NORMAL)
cv2.namedWindow("Thresh", cv2.WINDOW_NORMAL)
cv2.resizeWindow("Vision", 900, 600)
cv2.resizeWindow("Thresh", 900, 600)

# ===== HOME =====
home_deg = [-179.40, -43.11, -126.27, -98.10, 89.72, 0]
home_q = np.deg2rad(home_deg).tolist()
print("Moving to home position...")
rtde_c.moveJ(home_q, 0.5, 1.0)
print("Reached home position.")
time.sleep(2)
print("Reached home. Start control!")

# ================= VISION THREAD (≈20 Hz) =================
# Tách vision ra thread riêng để control loop không bị block
_vision_result = {
    "ellipses"  : [],
    "square"    : None,
    "thresh"    : None,
    "display"   : None,
}
_vision_lock   = threading.Lock()
_vision_stop   = threading.Event()
VISION_DT      = 0.02          # 50 Hz

def _vision_loop():
    while not _vision_stop.is_set():
        t_vis = time.time()
        frame = cam.read()
        if frame is None:
            time.sleep(0.005)
            continue

        display  = frame.copy()
        sq       = detect_square(display, H)
        
        # Lấy q tại thời điểm vision để loại obstacle trùng link
        q_snap   = rtde_r.getActualQ()
        el, thr  = detect_ellipses(frame, H, q_snap)

        cv2.rectangle(display, (ROI_X1, ROI_Y1), (ROI_X2, ROI_Y2), (255, 0, 0), 2)

        with _vision_lock:
            _vision_result["ellipses"] = el
            _vision_result["square"]   = sq
            _vision_result["thresh"]   = thr
            _vision_result["display"]  = display

        elapsed = time.time() - t_vis
        time.sleep(max(0.0, VISION_DT - elapsed))

vision_thread = threading.Thread(target=_vision_loop, daemon=True)
vision_thread.start()

# ================= GLOBAL TRACKING =================
prev_obs1 = None
prev_obs2 = None
MISS_LIMIT = 5
miss1 = 0
miss2 = 0
last_target = None
lost_count  = 0
MAX_LOST    = 15

# ===== PARAM =====
no_obs_printed = False
dt             = 0.02           # 50 Hz control loop
safety_margin  = 0.0
theta_min      = np.array([-1.5*np.pi]*6)
theta_max      = np.array([ 1.5*np.pi]*6)


def to2d_xz(p3):
    return np.array([p3[0], p3[2]])

def jointMapping(q_v):
    exp_term  = np.exp(-lamda*q_v)
    exp_term  = np.clip(exp_term, 1e-9, 1e9)
    theta     = (theta_max - theta_min)/(1+exp_term) + theta_min
    dg        = lamda*(theta_max-theta_min)*exp_term/((1+exp_term)**2)
    dg        = np.clip(dg, 1e-9, None)
    Jg        = np.diag(dg)
    return theta, Jg

def dist2(a, b):
    return np.linalg.norm(np.array([a[0], a[1]]) - np.array([b[0], b[1]]))
#================== UPDATE OBSTACLE IDS =================
# Hàm này dùng để gán ID cố định cho 2 obstacle gần nhất, 
# dựa trên vị trí của chúng so với frame trước đó.
#=========================================================
def update_obstacle_ids(ellipse_list):
    global prev_obs1, prev_obs2, miss1, miss2
    new_obs1 = None
    new_obs2 = None
    used = set() # đánh dấu các ellipse đã được gán ID để tránh trùng lặp

    if prev_obs1 is not None and len(ellipse_list) > 0:
        dmin, idx_best = 999, -1
        for i, e in enumerate(ellipse_list):
            d = dist2(prev_obs1, e)
            if d < dmin:
                dmin, idx_best = d, i
        if idx_best >= 0:
            new_obs1 = ellipse_list[idx_best]
            used.add(idx_best)
            miss1 = 0
        else:
            miss1 += 1
    else:
        miss1 += 1

    if prev_obs2 is not None:
        dmin, idx_best = 999, -1
        for i, e in enumerate(ellipse_list):
            if i in used:
                continue
            d = dist2(prev_obs2, e)
            if d < dmin:
                dmin, idx_best = d, i
        if idx_best >= 0:
            new_obs2 = ellipse_list[idx_best]
            used.add(idx_best)
            miss2 = 0
        else:
            miss2 += 1
    else:
        miss2 += 1

    remain = [ellipse_list[i] for i in range(len(ellipse_list)) if i not in used]
    if new_obs1 is None and len(remain) > 0:
        new_obs1 = remain.pop(0)
        miss1 = 0
    if new_obs2 is None and len(remain) > 0:
        new_obs2 = remain.pop(0)
        miss2 = 0

    if miss1 > MISS_LIMIT: new_obs1 = None
    if miss2 > MISS_LIMIT: new_obs2 = None

    prev_obs1 = new_obs1
    prev_obs2 = new_obs2

    result = []
    if new_obs1 is not None: result.append(new_obs1)
    if new_obs2 is not None: result.append(new_obs2)
    return result

# ========================= CONTROLLER ==========================
# Thay đổi: trả thêm p để tránh gọi JointKinematics lần 2
def highLevelController(x, theta, target, obs_list, axes_list):
    global no_obs_printed

    if not hasattr(highLevelController, "lastPrintTime"):
        highLevelController.lastPrintTime = time.time()

    theta_safe = np.clip(theta, theta_min + 1e-6, theta_max - 1e-6)
    ratio      = (theta_max - theta_min) / (theta_safe - theta_min)
    q_virtual  = -np.log(np.maximum(ratio - 1, 1e-9)) / lamda

    e  = (np.array([x[0], x[2]]) - np.array([target[0], target[2]])).reshape(1, -1) 
    #hàm reshape dùng chuyển đổi ma trận 1 chiều thành ma trận 2 chiều 
    # với 1 hàng và số cột tự động. Điều này giúp đảm bảo rằng phép nhân 
    # ma trận sau đó sẽ hoạt động đúng cách, vì e sẽ có kích thước (1, 2) 
    # thay vì (2,).
    distlog = np.zeros((3,6))
    # --- gọi JointKinematics 1 lần duy nhất ---
    p, Jp, T06, _ = kinematic.JointKinematics(theta)
    # p, Jp = kinematic.JointKinematics(theta)  # controller trả thêm p để tránh gọi lại ở ngoài
    Jv            = Jp[[0,2], :, 5]

    A_task        = gamma * e @ Jv
    xdot_d        = np.zeros((2,1))
    B             = (-gamma * e @ xdot_d).item() 
    # item()chuyển số ma trận 1x1 thành số thực để tránh lỗi khi tính Aplus * B sau này
    A_obs_total   = np.zeros((1, 6))

    if len(obs_list) == 0:
        if not no_obs_printed:
            print("No obstacles, moving straight to target.")
            no_obs_printed = True
    else:
        no_obs_printed = False
        for obs_pos, axes in zip(obs_list, axes_list):
            xobs_2d  = np.array([obs_pos[0], obs_pos[2]])
            xdot_obs = np.zeros((2,1))
            R1       = axes[0]
            R2       = 2 * R1 # vùng cảnh báo cách 1.5 lần bán trục lớn của ellipse
            alpha    = np.exp(-(R2**2 - R1**2)) / beta #beta càng lớn thì alpha càng nhỏ, làm tăng độ nhạy khi gần obstacle

            for i in range(1, 6): # chỉ xét từ link 3 đến 6 (bỏ 2 link đầu thường không va chạm) [0-link1, 1-link2, 2-link3, 3-link4, 4-link5, 5-link6]
                if i == 5:
                    xi  = np.array([x[0], x[2]])
                    Jvi = Jv
                else:
                    xi  = np.array([p[0,i], p[2,i]]) 
                    Jvi = Jp[[0,2], :, i]

                dist_vec = (xi - xobs_2d).reshape(1, -1) #chuyển thành ma trận 1x2
                d_iobs   = (dist_vec @ dist_vec.T).item() #tính khoảng cách và đưa về dạng float
                dist     = np.sqrt(d_iobs)
                distlog[:,i]= [dist, R1, R2] #log khoảng cách để phân tích sau này
                d_i      = np.exp(-(d_iobs - R1**2)/sigma) #sigma càng nhỏ thì d_i giảm nhanh hơn khi xa obstacle, làm tăng độ nhạy ở khoảng cách gần
                expTerm  = np.exp(-mu*(d_i - alpha))
                aii      = ai * mu * expTerm / (1 + expTerm)**2
                A_obs_i  = (aii * d_i * dist_vec @ Jvi) @ Ki
                A_obs_total += A_obs_i
                B += (aii * d_i * (dist_vec @ xdot_obs)).item()

                if dist < R1:
                    print(f"\nlink {i+1}: COLLISION!")
                elif dist < 1.5 * R1:
                    print(f"\nlink {i+1}: NEAR OBSTACLE")
                # print(f"\nlink {i+1}: dist={dist:.4f} R1={R1:.4f} R2={R2:.4f} d_i={d_i:.4f} A_obs_i={A_obs_i.flatten()} Jvi={Jvi.flatten()}")

    A = A_task - A_obs_total
    A = A.reshape(1, -1)

    if (A @ A.T) < 1e-6:
        Aplus = np.zeros((6,1))
    else:
        Aplus = A.T / (A @ A.T + 1e-3)

    rhs = -eta * A.T - Aplus * B

    _, Jg = jointMapping(q_virtual)
    if np.any(np.isnan(Jg)) or np.any(np.isinf(Jg)):
        print("Invalid Jg!")
        return np.zeros((6,1)), np.zeros((6,1)), p
    # print(f"\nA_task={A_task.flatten()} A_obs_total={A_obs_total.flatten()} B={B:.4f}")
    # if time.time() - highLevelController.lastPrintTime > 2.0:
    #     print(f"A={A.flatten()}")
    qdot_virtual      = K @ np.linalg.pinv(Jg) @ rhs #điều khiển trong không gian ảo qdot, sau đó map về theta_dot qua Jg
    qdot_virtual[0]   = 0
    qdot_virtual[4]   = 0
    qdot_virtual[5]   = 0
    theta_dot         = Jg @ qdot_virtual

    # Trả thêm p — tránh gọi JointKinematics lần 2 ở ngoài
    return qdot_virtual, theta_dot, p,distlog

# ========================= MAIN LOOP ==========================
try:
    step_count = 0
    rtde_c.setWatchdog(0.2)
    target = None

    # Chờ vision thread có dữ liệu đầu tiên
    time.sleep(0.3)

    while True:
        t_start    = rtde_c.initPeriod()
        start_time = time.time()
        step_count += 1
        elapsed    = step_count * dt

        # ===== ĐỌC KẾT QUẢ VISION (không block) =====
        with _vision_lock:
            ellipses   = list(_vision_result["ellipses"])
            square_data = _vision_result["square"]
            thresh      = _vision_result["thresh"]
            display     = _vision_result["display"]

        if display is None:
            rtde_c.kickWatchdog()
            continue

        # ===== ĐỌC ROBOT STATE — chỉ 1 lần =====
        q      = rtde_r.getActualQ()           # dùng chung cho cả controller
        tcp    = rtde_r.getActualTCPPose()
        x_curr = np.array(tcp[:3])
        theta  = np.array(q)

        # ===== TARGET =====
        if square_data is not None:
            x_sq, z_sq = square_data[1], square_data[2]
            target      = np.array([x_sq, 0.110, z_sq + 0.05])
            last_target = target.copy()
            lost_count  = 0
            cv2.putText(display, "TARGET LOCKED",
                        (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            lost_count += 1
            if lost_count <= MAX_LOST and last_target is not None:
                target = last_target.copy()
                cv2.putText(display, "TARGET HOLD",
                            (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            else:
                target = None
                cv2.putText(display, "NO TARGET",
                            (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # ===== HIỂN THỊ =====
        if thresh is not None:
            cv2.imshow("Thresh", thresh)
        cv2.imshow("Vision", display)

        if target is None:
            rtde_c.speedJ([0]*6, acceleration=0.5, time=dt)
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        # ===== TRACKING =====
        ellipse_tracked = update_obstacle_ids(ellipses)

        obs_list   = []
        axes_list  = []
        obs1_x = obs1_z = obs1_a = obs1_b = 0.0
        obs2_x = obs2_z = obs2_a = obs2_b = 0.0

        for idx, obs in enumerate(ellipse_tracked):
            x_c, z_c, a_m, b_m, ellipse_full = obs
            a_inflated   = a_m + safety_margin
            b_inflated   = b_m + safety_margin
            obs_list.append(np.array([x_c, 0.110, z_c]))
            axes_list.append(np.array([a_inflated, a_inflated, b_inflated]))
            cv2.ellipse(display, ellipse_full, (0, 255, 0), 2)
            (cx_e, cy_e) = ellipse_full[0]
            cv2.putText(display, f"OBS{idx+1}:({x_c:.3f},{z_c:.3f})",
                        (int(cx_e)-60, int(cy_e)-20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)
            cv2.putText(display, f"a={a_m:.3f} b={b_m:.3f}",
                        (int(cx_e)-60, int(cy_e)+15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 255), 1)

        if len(ellipse_tracked) >= 1:
            e = ellipse_tracked[0]; obs1_x,obs1_z,obs1_a,obs1_b = e[0],e[1],e[2],e[3]
        if len(ellipse_tracked) >= 2:
            e = ellipse_tracked[1]; obs2_x,obs2_z,obs2_a,obs2_b = e[0],e[1],e[2],e[3]
        # print(f"\rx_obs1={obs1_x:.3f} z_obs1={obs1_z:.3f} a_obs1={obs1_a:.3f} b_obs1={obs1_b:.3f} | x_obs2={obs2_x:.3f} z_obs2={obs2_z:.3f} a_obs2={obs2_a:.3f} b_obs2={obs2_b:.3f}")
        # ===== CONTROLLER =====
        try:
            qdot_virtual, theta_dot, p, distlog = highLevelController(
                x_curr, theta, target, obs_list, axes_list
            )
        except Exception as ex:
            print("\nController ERROR:", ex)
            break

        if np.any(np.isnan(theta_dot)) or np.any(np.isinf(theta_dot)):
            print("\nNaN detected → STOP")
            break

        vmax      = 0.3
        theta_dot = vmax * np.tanh(theta_dot / vmax)

        # ===== STOP CHECK =====
        dist = np.linalg.norm(x_curr - target)
        if dist < 0.005:
            rtde_c.speedJ([0]*6, acceleration=0.5, time=dt)
            print(f"\nReached target! pos=[{x_curr[0]:.4f},{x_curr[1]:.4f},{x_curr[2]:.4f}] t={elapsed:.2f}s")
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        # ===== SEND =====
        safe_speed = theta_dot.flatten().astype(float).tolist()
        rtde_c.speedJ(safe_speed, acceleration=1.0, time=dt)

        if step_count % int(1.0/dt) == 0:
            print(f"\rv={theta_dot.flatten().round(3)} | dist={dist:.4f} | "
                  f"pos=({x_curr[0]:.3f},{x_curr[1]:.3f},{x_curr[2]:.3f})",
                  end="", flush=True)

        # ===== LOG ASYNC — put() không block =====
        t_now      = time.time() - t0
        tcp_speed  = rtde_r.getActualTCPSpeed()
        log_line   = (
            f"{t_now:.4f},"
            f"{tcp[0]:.6f},{tcp[1]:.6f},{tcp[2]:.6f},"
            f"{tcp[3]:.6f},{tcp[4]:.6f},{tcp[5]:.6f},"
            f"{tcp_speed[0]:.6f},{tcp_speed[1]:.6f},{tcp_speed[2]:.6f},"
            f"{tcp_speed[3]:.6f},{tcp_speed[4]:.6f},{tcp_speed[5]:.6f},"
            f"{p[0,0]:.6f},{p[1,0]:.6f},{p[2,0]:.6f},"
            f"{p[0,1]:.6f},{p[1,1]:.6f},{p[2,1]:.6f},"
            f"{p[0,2]:.6f},{p[1,2]:.6f},{p[2,2]:.6f},"
            f"{p[0,3]:.6f},{p[1,3]:.6f},{p[2,3]:.6f},"
            f"{p[0,4]:.6f},{p[1,4]:.6f},{p[2,4]:.6f},"
            f"{p[0,5]:.6f},{p[1,5]:.6f},{p[2,5]:.6f},"
            f"{distlog[0,0]:.6f},{distlog[0,1]:.6f},{distlog[0,2]:.6f},"
            f"{distlog[0,3]:.6f},{distlog[0,4]:.6f},{distlog[0,5]:.6f},"
            f"{distlog[1,0]:.6f},"
            f"{distlog[2,0]:.6f},"
            f"{theta[0]:.6f},{theta[1]:.6f},{theta[2]:.6f},"
            f"{theta[3]:.6f},{theta[4]:.6f},{theta[5]:.6f},"
            f"{theta_min[0]:.6f},{theta_min[1]:.6f},{theta_min[2]:.6f},"
            f"{theta_min[3]:.6f},{theta_min[4]:.6f},{theta_min[5]:.6f},"
            f"{theta_max[0]:.6f},{theta_max[1]:.6f},{theta_max[2]:.6f},"
            f"{theta_max[3]:.6f},{theta_max[4]:.6f},{theta_max[5]:.6f},"
            f"{target[0]:.6f},{target[2]:.6f},"
            f"{obs1_x:.6f},{obs1_z:.6f},{obs1_a:.6f},{obs1_b:.6f},"
            f"{obs2_x:.6f},{obs2_z:.6f},{obs2_a:.6f},{obs2_b:.6f}\n"
        )
        try:
            log_queue.put_nowait(log_line)    # không chờ, bỏ qua nếu queue đầy
        except queue.Full:
            pass

        # Đo thời gian thực mỗi 50 bước để giám sát period slip
        if step_count % 50 == 0:
            loop_ms = (time.time() - start_time) * 1000
            print(f"  [diag] loop={loop_ms:.1f}ms  dist={dist:.4f}")

        rtde_c.waitPeriod(t_start)
        rtde_c.kickWatchdog()

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

except KeyboardInterrupt:
    print("Stopped")

finally:
    print("\nStopping robot safely...")
    _vision_stop.set()
    _log_stop.set()

    try:
        rtde_c.speedJ([0]*6, acceleration=0.1, time=dt)
        time.sleep(0.1)
        rtde_c.speedStop()
    except:
        pass
    try:
        rtde_c.stopScript()
    except:
        pass

    log_thread.join(timeout=3.0)    # chờ writer flush hết trước khi thoát
    cam.close()
    cv2.destroyAllWindows()
    print("Done.")