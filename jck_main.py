# -- coding: utf-8 --
from rtde_receive import RTDEReceiveInterface
from rtde_control import RTDEControlInterface
import numpy as np
import time
import cv2
import ki_urdf as kinematic

import os
import sys
from ctypes import WinDLL

# ===== SDK ROOT =====
SDK_ROOT = r"C:\Program Files\HuarayTech\MV Viewer"

# ===== PYTHON API =====
PY_API = os.path.join(
    SDK_ROOT,
    r"Development\Samples\Python\IMV\Common"
)

# ===== DLL PATH =====
DLL_PATH = os.path.join(
    SDK_ROOT,
    r"Application\x64"
)

# add python module path
sys.path.append(PY_API)

# add dll search path
os.add_dll_directory(DLL_PATH)

# optional
os.environ["PATH"] += ";" + DLL_PATH

# test dll
WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))

print("DLL OK")

from dahua_control import DahuaCamera
from DetectEllipsoid import detect_ellipses, ROI_X1, ROI_Y1, ROI_X2, ROI_Y2
from DetectSquare import detect_square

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

# === LOG ===
folder = "logs_jck"
os.makedirs(folder, exist_ok=True)
base_name = "obs"
i = 1
while True:
    filename = os.path.join(folder, f"{base_name}_{i}.csv")
    if not os.path.exists(filename):
        break
    i += 1

# Header CSV
with open(filename, "w") as f:
    f.write("timestamp,"
            "actual_TCP_pose_0,actual_TCP_pose_1,actual_TCP_pose_2,"
            "actual_TCP_pose_3,actual_TCP_pose_4,actual_TCP_pose_5,"
            "actual_TCP_speed_0,actual_TCP_speed_1,actual_TCP_speed_2,"
            "actual_TCP_speed_3,actual_TCP_speed_4,actual_TCP_speed_5,"
            "target_x,target_z,"
            "obs1_x,obs1_z,obs1_a,obs1_b,"
            "obs2_x,obs2_z,obs2_a,obs2_b\n")
log_f = open(filename, "a")
t0 = time.time()

# ================= CALIB =================
pts_img = np.array([
    [817, 548], [1164, 548], [1164, 395],
    [974, 690], [686, 692], [687, 468]
], dtype=np.float32)

pts_robot = np.array([
    [-0.379, 0.298], [-0.224, 0.298], [-0.224, 0.366],
    [-0.309, 0.234], [-0.4396, 0.234], [-0.439, 0.335]
], dtype=np.float32)

H, _ = cv2.findHomography(pts_img, pts_robot)

print("Running")

cv2.namedWindow("Vision", cv2.WINDOW_NORMAL)
cv2.namedWindow("Thresh", cv2.WINDOW_NORMAL)

cv2.resizeWindow("Vision", 900, 600)
cv2.resizeWindow("Thresh", 900, 600)
# ===== HOME =====
home_deg = [-179.40, -42.14, -132.36, -92.97, 89.72, 0]
home_q = np.deg2rad(home_deg).tolist()
print("Moving to home position...")
rtde_c.moveJ(home_q, 0.5, 1.0)
print("Reached home position.")
time.sleep(2)
print("Reached home. Start control!")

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
dt = 0.05
safety_margin = 0.03
theta_min = np.array([-2*np.pi]*6)
theta_max = np.array([ 2*np.pi]*6)

# ===== CONTROL PARAM =====
lamda = 1
gamma = 15
eta   = 1
mu    = 8
ai    = 10
beta  = 0.9
sigma = 0.1
Ki = np.diag([1,1,1,1,1,3])
K = np.eye(6)

def to2d_xz(p3):
    return np.array([p3[0], p3[2]])

def jointMapping(q_v):
    #chống overflow exp
    exp_term = np.exp(-lamda*q_v)
    exp_term = np.clip(exp_term, 1e-9, 1e9)
    theta = (theta_max - theta_min)/(1+exp_term) + theta_min
    dg = lamda*(theta_max-theta_min)*exp_term/((1+exp_term)**2)
    dg = np.clip(dg, 1e-9, None)
    Jg = np.diag(dg)
    return theta, Jg

# ========================= TRACKING ==========================
def dist2(a, b):
    return np.linalg.norm(np.array([a[0], a[1]]) - np.array([b[0], b[1]]))

def update_obstacle_ids(ellipse_list):
    global prev_obs1, prev_obs2, miss1, miss2

    new_obs1 = None
    new_obs2 = None
    used = set()

    # ===== TRACK OBS1 =====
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

    # ===== TRACK OBS2 =====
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

    # ===== VẬT MỚI NẾU CÒN DƯ =====
    remain = [ellipse_list[i] for i in range(len(ellipse_list)) if i not in used]
    if new_obs1 is None and len(remain) > 0:
        new_obs1 = remain.pop(0)
        miss1 = 0
    if new_obs2 is None and len(remain) > 0:
        new_obs2 = remain.pop(0)
        miss2 = 0

    # ===== MẤT DẤU QUÁ LÂU THÌ XOÁ =====
    if miss1 > MISS_LIMIT:
        new_obs1 = None
    if miss2 > MISS_LIMIT:
        new_obs2 = None

    prev_obs1 = new_obs1
    prev_obs2 = new_obs2

    result = []
    if new_obs1 is not None:
        result.append(new_obs1)
    if new_obs2 is not None:
        result.append(new_obs2)
    return result

# ========================= CONTROLLER ==========================
def highLevelController(x, theta, target, obs_list, axes_list):
    global no_obs_printed

    if not hasattr(highLevelController, "lastPrintTime"):
        highLevelController.lastPrintTime = time.time()

    # ===== SAFE MAPPING =====
    theta_safe = np.clip(theta, theta_min + 1e-6, theta_max - 1e-6)
    ratio = (theta_max - theta_min) / (theta_safe - theta_min)
    q_virtual = -np.log(np.maximum(ratio - 1, 1e-9)) / lamda

    # ===== ERROR =====
    e = (np.array([x[0], x[2]]) - np.array([target[0], target[2]])).reshape(1, -1)

    # ===== JACOBIAN =====
    p, Jp, T06, _ = kinematic.JointKinematics(theta)
    Jv = Jp[[0,2], :, 5]

    A_task = gamma * e @ Jv
    xdot_d = np.zeros((2,1))
    B = (-gamma * e @ xdot_d).item()
    A_obs_total = np.zeros((1, 6))

    # ===== OBSTACLE HANDLING =====
    if len(obs_list) == 0:
        if not no_obs_printed:
            print("No obstacles, moving straight to target.")
            no_obs_printed = True
    else:
        no_obs_printed = False

        for obs_pos, axes in zip(obs_list, axes_list):
            xobs_2d = np.array([obs_pos[0], obs_pos[2]])
            xdot_obs = np.zeros((2,1))
            R1 = axes[0]
            R2 = 1.5 * R1

            alpha = np.exp(-(R2**2 - R1**2)) / beta

            for i in range(5, 6):
                if i == 5:
                    xi  = np.array([x[0], x[2]])
                    Jvi = Jv
                else:
                    xi  = np.array([p[0,i], p[2,i]])
                    Jvi = Jp[[0,2], :, i]

                dist_vec = (xi - xobs_2d).reshape(1, -1)
                d_iobs   = (dist_vec @ dist_vec.T).item()
                dist     = np.sqrt(d_iobs)

                d_i = np.exp(-(d_iobs - R1**2)/sigma)

                expTerm = np.exp(-mu*(d_i - alpha))
                aii = ai * mu * expTerm / (1 + expTerm)**2

                A_obs_i = (aii * d_i * dist_vec @ Jvi) @ Ki
                A_obs_total += A_obs_i

                B += (aii * d_i * (dist_vec @ xdot_obs)).item()

                if dist < R1:
                    print("\n COLLISION!")
                elif dist < 1.5 * R1:
                    print("\n NEAR OBSTACLE")

    # ===== FINAL CONTROL =====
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
        return np.zeros((6,1)), np.zeros((6,1))

    qdot_virtual = K @ np.linalg.pinv(Jg) @ rhs

    # ===== GIỮ 2D =====
    qdot_virtual[0] = 0
    qdot_virtual[4] = 0
    qdot_virtual[5] = 0

    theta_dot = Jg @ qdot_virtual
    return qdot_virtual, theta_dot

# ========================= MAIN LOOP ==========================
try:
    step_count = 0
    rtde_c.setWatchdog(0.2)
    target = None

    while True:
        
        t_start = rtde_c.initPeriod()
        start_time = time.time()
        step_count += 1
        elapsed = step_count * dt

        # ================= CAMERA =================
        frame = cam.read()
        if frame is None:
            rtde_c.kickWatchdog()
            continue
        display = frame.copy()

        # ===== DETECT TARGET (SQUARE) =====
        square_data = detect_square(display, H)

        # ===== DETECT OBSTACLE (ELLIPSE) =====
        q = rtde_r.getActualQ()
        ellipses, thresh = detect_ellipses(frame, H, q)

        # Vẽ ROI
        cv2.rectangle(display, (ROI_X1, ROI_Y1), (ROI_X2, ROI_Y2), (255, 0, 0), 2)
        # ===== UI =====
        cv2.imshow("Thresh", thresh)
        cv2.imshow("Vision", display)
        # ================= TARGET =================
        if square_data is not None:
            x_sq, z_sq = square_data[1], square_data[2]
            target_x = x_sq
            target_z = z_sq
            offset_z = 0.015
            target = np.array([x_sq, 0.110, z_sq + offset_z])
            last_target = target.copy()
            lost_count = 0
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

        # ================= NO TARGET → STOP =================
        if target is None:
            rtde_c.speedJ([0]*6, acceleration=0.1, time=dt)
            # cv2.imshow("Thresh", thresh)
            # cv2.imshow("Vision", display)
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        # ===== TRACKING: chọn 2 vật cản ổn định nhất =====
        ellipse_tracked = update_obstacle_ids(ellipses)
        # ================= BUILD OBS LIST =================
        obs_list   = []
        axes_list  = []
        obs1_x, obs1_z, obs1_a, obs1_b = 0.0, 0.0, 0.0, 0.0
        obs2_x, obs2_z, obs2_a, obs2_b = 0.0, 0.0, 0.0, 0.0

        for idx, obs in enumerate(ellipse_tracked):
            x_c, z_c, a_m, b_m, ellipse_full = obs

            # Inflate bán trục với safety margin
            a_inflated = a_m + safety_margin
            b_inflated = b_m + safety_margin
            
            obs_list.append(np.array([x_c, 0.110, z_c]))
            # axes[0] = R1 dùng cho controller (bán trục lớn trong mặt phẳng XZ)
            obs_list_axes = np.array([a_inflated, a_inflated, b_inflated])
            axes_list.append(obs_list_axes)

            # Vẽ
            cv2.ellipse(display, ellipse_full, (0, 255, 0), 2)
            (cx_e, cy_e) = ellipse_full[0]
            cv2.putText(display,
                        f"OBS{idx+1}:({x_c:.3f},{z_c:.3f})",
                        (int(cx_e)-60, int(cy_e)-20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)
            cv2.putText(display,
                        f"a={a_m:.3f} b={b_m:.3f}",
                        (int(cx_e) - 60, int(cy_e) + 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 255), 1)
        # Ghi log từng obstacle
        if len(ellipse_tracked) >= 1:
            e = ellipse_tracked[0]
            obs1_x, obs1_z, obs1_a, obs1_b = e[0], e[1], e[2], e[3]
        if len(ellipse_tracked) >= 2:
            e = ellipse_tracked[1]
            obs2_x, obs2_z, obs2_a, obs2_b = e[0], e[1], e[2], e[3]

        # ================= ROBOT STATE =================
        tcp    = rtde_r.getActualTCPPose()
        x_curr = np.array(tcp[:3])
        theta  = np.array(rtde_r.getActualQ())

        # ================= CONTROLLER =================
        try:
            qdot_virtual, theta_dot = highLevelController(
                x_curr, theta, target, obs_list, axes_list
            )
        except Exception as e:
            print("\nController ERROR:", e)
            break
        
        # check NaN
        if np.any(np.isnan(theta_dot)) or np.any(np.isinf(theta_dot)):
            print("\nNaN detected → STOP")
            break

        vmax = 0.3
        theta_dot = vmax * np.tanh(theta_dot / vmax)

        # ===== FK để lấy vị trí joint =====
        p, _, _, _ = kinematic.JointKinematics(theta)

        # ===== LOG =====
        log_line = f"{elapsed:.4f}"
        for i in range(6):
            log_line += f",{p[0,i]:.4f},{p[1,i]:.4f},{p[2,i]:.4f}"
        for i in range(6):
            log_line += f",{theta_dot[i,0]:.4f}"
        log_f.write(log_line + "\n")

        # ===== STOP =====
        dist = np.linalg.norm(x_curr - target)
        if dist < 0.01:
            total_time = elapsed
            rtde_c.speedJ([0]*6, acceleration=0.1, time=dt)
            print(f"\nReached target! x=[{x_curr[0]:.4f}, {x_curr[1]:.4f}, {x_curr[2]:.4f}] Time = {total_time:.2f} s")
            # cv2.imshow("Thresh", thresh)
            # cv2.imshow("Vision", display)
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        # ===== SEND =====
        safe_speed = theta_dot.flatten().astype(float).tolist()
        rtde_c.speedJ(safe_speed, acceleration=0.1, time=dt)

        
        if step_count % int(1.0/dt) == 0:
            print(f"\rv={theta_dot.round(3)} | "
                  f"dist={dist:.4f} | "
                  f"pos=({x_curr[0]:.3f}, {x_curr[1]:.3f}, {x_curr[2]:.3f})",
                  end="", flush=True)
        if step_count % 125 == 0:
            print(f"Thời gian xử lý: {(time.time() - start_time)*1000:.2f} ms")
        rtde_c.waitPeriod(t_start)
        rtde_c.kickWatchdog()

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        # ===== LOG =====
        tcp_speed = rtde_r.getActualTCPSpeed()
        t_now = time.time() - t0
        
        target_x = target[0]
        target_z = target[2]

        log_f.write(
            f"{t_now:.4f},"
            f"{tcp[0]:.6f},{tcp[1]:.6f},{tcp[2]:.6f},"
            f"{tcp[3]:.6f},{tcp[4]:.6f},{tcp[5]:.6f},"
            f"{tcp_speed[0]:.6f},{tcp_speed[1]:.6f},{tcp_speed[2]:.6f},"
            f"{tcp_speed[3]:.6f},{tcp_speed[4]:.6f},{tcp_speed[5]:.6f},"
            f"{target_x:.6f},{target_z:.6f},"
            f"{obs1_x:.6f},{obs1_z:.6f},{obs1_a:.6f},{obs1_b:.6f},"
            f"{obs2_x:.6f},{obs2_z:.6f},{obs2_a:.6f},{obs2_b:.6f}\n"
        )
        if step_count % 25 == 0:
            log_f.flush()
            

except KeyboardInterrupt:
    print("Stopped")

finally:
    print("\nStopping robot safely...")
    try:
        log_f.close()
    except:
        pass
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
    log_f.close()
    cam.close()
    cv2.destroyAllWindows()