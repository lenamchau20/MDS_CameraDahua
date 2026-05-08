# -- coding: utf-8 --
"""
mds_main.py
File chính: MDS với vật cản ellipsoid.
Detect vật cản được gọi từ module con: DetectEllipsoid.py và DetectSquare.py
"""

import cv2
import numpy as np
import os
import time
from dahua_control import DahuaCamera
from rtde_receive import RTDEReceiveInterface
from rtde_control import RTDEControlInterface

from DetectEllipsoid import detect_ellipses, ROI_X1, ROI_Y1, ROI_X2, ROI_Y2
from DetectSquare import detect_square

# ================= ROBOT =================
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

# ================= LOG CONFIG =================
folder = "logs0805"
os.makedirs(folder, exist_ok=True)
base_name = "1obs"
i = 1
while True:
    filename = os.path.join(folder, f"{base_name}_{i}.csv")
    if not os.path.exists(filename):
        break
    i += 1

# Header CSV: thay obs_r -> obs_a (bán trục lớn), obs_b (bán trục nhỏ)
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
# H = np.array([
#     [ 4.97219860e-04, -2.39146879e-05, -8.10292106e-01],
#     [ 1.09435085e-05, -4.83273224e-04,  5.74479744e-01],
#     [ 3.78733414e-05,  6.78295306e-05,  1.00000000e+00]
#     ])
# ================= CALIB =================
pts_img = np.array([
    [995, 600], [696, 600], [733, 1025],
    [998, 1025], [1027,904], [805, 904]
], dtype=np.float32)

pts_robot = np.array([
    [-0.312, 0.270], [-0.446, 0.270], [-0.426, 0.080],
    [-0.31, 0.080], [-0.297, 0.130], [-0.395, 0.130]
], dtype=np.float32)

H, _ = cv2.findHomography(pts_img, pts_robot)

# ================= GLOBAL TRACKING =================
target = None
prev_obs1 = None
prev_obs2 = None
MISS_LIMIT = 5
miss1 = 0
miss2 = 0

# ================= PARAM =================
kc = 0.5
dt = 0.0125          # 80Hz
v_max = 0.08
rho_val = 0.001
safety_margin = 0.03
ree = 0.03
rtde_c.setWatchdog(0.1)

# ================= HELPER FUNCTIONS =================
def to2d_xz(p3):
    return np.array([p3[0], p3[2]])

# ===== GAMMA FUNCTION =====
def mu2d(x2d, obs2d, axes2d):
    dx = x2d - obs2d
    val = np.sqrt(
        (dx[0] / axes2d[0]) ** 2 +
        (dx[1] / axes2d[1]) ** 2
    )
    if val < 1e-6:
        return 1.0
    return 1.0 / val

def gamma_distance2d(x2d, obs2d, axes2d):
    dx = x2d - obs2d
    d = np.linalg.norm(dx)
    mu_val = mu2d(x2d, obs2d, axes2d)
    return 1 + max(d * (1 - mu_val), 0)

# ==== GRADIENT GAMMA ======
def gradient_gamma2d(x2d, obs2d, axes2d):
    dx = x2d - obs2d
    g = np.sqrt(
        (dx[0] / axes2d[0]) ** 2 +
        (dx[1] / axes2d[1]) ** 2
    )
    if g < 1e-6:
        return np.zeros(2)
    return np.array([
        dx[0] / (axes2d[0] ** 2 * g),
        dx[1] / (axes2d[1] ** 2 * g)
    ])

# ===== MODULATION MATRIX =====
def modulatedDS2d(x2d, obs_list, axes_list, rho_list, ree):
    kObst = len(obs_list)
    if kObst == 0:
        return np.eye(2)

    gamma_eff = np.ones(kObst)
    grad_gamma = np.zeros((2, kObst))

    for k in range(kObst):
        obs2d = to2d_xz(obs_list[k])
        axes2d = np.array([axes_list[k][0], axes_list[k][2]])

        g = gamma_distance2d(x2d, obs2d, axes2d)
        grad_gamma[:, k] = gradient_gamma2d(x2d, obs2d, axes2d)

        if g > 1 + ree:
            gamma_eff[k] = g - ree
        else:
            gamma_eff[k] = 1.0

    eps_d = 1e-9
    gminus1 = np.maximum(gamma_eff - 1, eps_d)
    M_total = np.eye(2)

    for k in range(kObst):
        if kObst > 1:
            gk = gminus1[k]
            gi = gminus1.copy()
            frac = gi / (gk + gi)
            frac[k] = 1.0
            weight = np.prod(frac)
        else:
            weight = 1.0

        n = grad_gamma[:, k]
        norm_n = np.linalg.norm(n)
        if norm_n < 1e-6:
            continue

        n = n / norm_n
        t = np.array([-n[1], n[0]])
        E = np.column_stack((n, t))

        g_eff = max(gamma_eff[k], 1.0001)
        lam1 = 1 - weight / (g_eff ** (1 / rho_list[k]))
        lam2 = 1 + weight / (g_eff ** (1 / rho_list[k]))

        D = np.diag([lam1, lam2])
        Mk = E @ D @ E.T
        M_total = Mk @ M_total

    return M_total

# ===== CHECK COLLISION =====
def check_collision_2d(x2d, obs_list, axes_list):
    for k in range(len(obs_list)):
        obs2d = to2d_xz(obs_list[k])
        axes2d = np.array([axes_list[k][0], axes_list[k][2]])
        if gamma_distance2d(x2d, obs2d, axes2d) <= 1.0:
            return True
    return False

# ========================= TRACKING ==========================
def dist2(a, b):
    """Khoảng cách 2D giữa hai obstacle (dùng x, z)."""
    return np.linalg.norm(np.array([a[0], a[1]]) - np.array([b[0], b[1]]))


def update_obstacle_ids(ellipse_list):
    """
    Tracking 2 vật cản qua các frame bằng nearest-neighbour.
    ellipse_list: list of (x_r, z_r, a_m, b_m, ellipse_full)
    """
    global prev_obs1, prev_obs2, miss1, miss2

    new_obs1 = None
    new_obs2 = None
    used = set()

    # ===== TRACK OBS1 =====
    if prev_obs1 is not None and len(ellipse_list) > 0:
        dmin = 999
        idx_best = -1
        for i, e in enumerate(ellipse_list):
            d = dist2(prev_obs1, e)
            if d < dmin:
                dmin = d
                idx_best = i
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
        dmin = 999
        idx_best = -1
        for i, e in enumerate(ellipse_list):
            if i in used:
                continue
            d = dist2(prev_obs2, e)
            if d < dmin:
                dmin = d
                idx_best = i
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

# ========================= MAIN ==========================
print("\n--- SYSTEM RUNNING ---")

try:
    step_count = 0
    
    target_x, target_z = 0.0, 0.0
    last_target = None
    lost_count = 0
    MAX_LOST = 15

    while True:
        t_start = rtde_c.initPeriod()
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
        ellipses, thresh = detect_ellipses(display, H, q)

        # Vẽ ROI lên display
        cv2.rectangle(display, (ROI_X1, ROI_Y1), (ROI_X2, ROI_Y2), (255, 0, 0), 2)

        # ================= TARGET (SQUARE) =================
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

        # ================= ROBOT STATE =================
        tcp = rtde_r.getActualTCPPose()
        x_curr = np.array(tcp[:3])
        x2d = to2d_xz(x_curr)

        # ===== TRACKING: chọn 2 vật cản ổn định nhất =====
        ellipse_tracked = update_obstacle_ids(ellipses)

        # ================= BUILD OBS LIST =================
        obs_list = []
        axes_list = []
        obs1_x, obs1_z, obs1_a, obs1_b = 0.0, 0.0, 0.0, 0.0
        obs2_x, obs2_z, obs2_a, obs2_b = 0.0, 0.0, 0.0, 0.0

        for idx, obs in enumerate(ellipse_tracked):
            x_c, z_c, a_m, b_m, ellipse_full = obs

            # Inflate bán trục với safety margin
            a_inflated = a_m + safety_margin
            b_inflated = b_m + safety_margin

            # Đưa vào obs_list dạng 3D (y cố định = 0.110)
            obs_list.append(np.array([x_c, 0.110, z_c]))

            # axes_list[k] = [axis_x, axis_y, axis_z]
            # MDS dùng axis_x (index 0) và axis_z (index 2) cho mặt phẳng XZ
            obs_list_axes = np.array([a_inflated, a_inflated, b_inflated])
            axes_list.append(obs_list_axes)

            # ===== VẼ ELLIPSE LÊN DISPLAY =====
            cv2.ellipse(display, ellipse_full, (0, 255, 0), 2)
            (cx_e, cy_e) = ellipse_full[0]
            cv2.putText(display,
                        f"OBS{idx+1}:({x_c:.3f},{z_c:.3f})",
                        (int(cx_e) - 60, int(cy_e) - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)
            cv2.putText(display,
                        f"a={a_m:.3f} b={b_m:.3f}",
                        (int(cx_e) - 60, int(cy_e) + 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 255), 1)

            # if step_count % 10 == 0:
            #     print(f"OBS {idx+1}: X={x_c:.3f} | Z={z_c:.3f} | a={a_m:.3f} | b={b_m:.3f}")

        # Ghi log từng obstacle
        if len(ellipse_tracked) >= 1:
            e = ellipse_tracked[0]
            obs1_x, obs1_z, obs1_a, obs1_b = e[0], e[1], e[2], e[3]
        if len(ellipse_tracked) >= 2:
            e = ellipse_tracked[1]
            obs2_x, obs2_z, obs2_a, obs2_b = e[0], e[1], e[2], e[3]

        # ================= NO TARGET → STOP =================
        if target is None:
            rtde_c.speedL([0, 0, 0, 0, 0, 0], 0.5, dt)
            cv2.imshow("MDS Vision", display)
            cv2.imshow("Thresh", thresh)
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        target2d = to2d_xz(target)

        # ================= COLLISION CHECK =================
        if check_collision_2d(x2d, obs_list, axes_list):
            print("COLLISION WARNING")
            rtde_c.speedStop()
            break

        # ================= NOMINAL =================
        v_nominal = -kc * (x2d - target2d)

        # ================= MDS =================
        rho_list = [rho_val] * len(obs_list)
        M2d = modulatedDS2d(x2d, obs_list, axes_list, rho_list, ree)
        v_safe_2d = M2d @ v_nominal

        # ================= LIMIT SPEED =================
        norm_v = np.linalg.norm(v_safe_2d)
        if norm_v > v_max:
            v_safe_2d = v_safe_2d / norm_v * v_max

        # ================= MAP TO 3D =================
        v_safe = np.array([v_safe_2d[0], 0.0, v_safe_2d[1]])

        # ================= STOP CONDITION =================
        dist_to_target = np.linalg.norm(x_curr - target)
        if dist_to_target < 0.01:
            total_time = elapsed
            rtde_c.speedL([0, 0, 0, 0, 0, 0], 0.2, dt)
            print(f"\nReached target! x=[{x_curr[0]:.4f}, {x_curr[1]:.4f}, {x_curr[2]:.4f}] Time = {total_time:.2f} s")
            cv2.imshow("MDS Vision", display)
            cv2.imshow("Thresh", thresh)
            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue

        # ================= SEND COMMAND =================
        cmd = [v_safe[0], v_safe[1], v_safe[2], 0, 0, 0]
        rtde_c.speedL(cmd, acceleration=1.0, time=dt)

        # ================= UI =================
        cv2.imshow("MDS Vision", display)
        cv2.imshow("Thresh", thresh)
        rtde_c.waitPeriod(t_start)
        rtde_c.kickWatchdog()

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        # ================= LOG =================
        tcp = rtde_r.getActualTCPPose()
        tcp_speed = rtde_r.getActualTCPSpeed()
        t_now = time.time() - t0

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
    print("\n[Stopped]")

finally:
    print("Shutting down...")
    try:
        rtde_c.speedStop()
        rtde_c.stopScript()
    except:
        pass

    log_f.close()
    cam.close()
    cv2.destroyAllWindows()