# -- coding: utf-8 --
# ================================================================
#  jck_main_mp.py  —  Multiprocessing Vision + Async Log
#
#  So sánh với jck_main_optimized.py (threading):
#   threading  → GIL vẫn chia sẻ CPU, vision nặng vẫn cướp thời
#                gian của control loop khi GIL được giữ lâu
#   multiprocessing → Vision chạy trên core riêng, GIL độc lập
#                     → control loop 50 Hz ổn định tuyệt đối
#
#  Kiến trúc:
#   ┌─────────────────────┐     shared_q (Array 'd'×6)     ┌──────────────────────┐
#   │   MAIN PROCESS      │ ──────────────────────────────► │   VISION PROCESS     │
#   │  (Control 50 Hz)    │                                  │  (Vision ~20 Hz)     │
#   │  RTDE read/write    │ ◄──────────────────────────────  │  DahuaCamera         │
#   │  Controller         │     result_queue (latest val)    │  detect_square       │
#   │  Log async (thread) │                                  │  detect_ellipses     │
#   └─────────────────────┘                                  │  cv2.imshow          │
#                                                            └──────────────────────┘
#
#  QUAN TRỌNG (Windows): cần bảo vệ entry point bằng
#  `if __name__ == "__main__":` để tránh spawn vô hạn.
# ================================================================

import multiprocessing as mp
import multiprocessing.shared_memory as shm
import threading
import queue
import numpy as np
import time
import cv2
import os
import sys
from ctypes import WinDLL

# ================================================================
#  CẤU HÌNH CHUNG (cả 2 process dùng)
# ================================================================
SDK_ROOT  = r"C:\Program Files\HuarayTech\MV Viewer"
PY_API    = os.path.join(SDK_ROOT, r"Development\Samples\Python\IMV\Common")
DLL_PATH  = os.path.join(SDK_ROOT, r"Application\x64")
IP        = "169.254.200.99"

VISION_DT = 0.05          # ~20 Hz vision
CTRL_DT   = 0.02          # 50  Hz control

# Kích thước frame cố định (chỉnh theo camera thực tế)
FRAME_H   = 1200
FRAME_W   = 1920
FRAME_C   = 3
FRAME_BYTES = FRAME_H * FRAME_W * FRAME_C  # bytes của 1 frame BGR

# ================================================================
#  VISION PROCESS
#  Nhận: shared_q (Array 6 double), shm_name (tên shared memory frame)
#        result_queue (mp.Queue maxsize=1), stop_event
#  Gửi: (ellipses, square_data) qua result_queue
#        frame BGR mới nhất vào shared memory (để main vẽ GUI nếu cần)
# ================================================================
def vision_process_fn(shared_q, shm_name, result_queue, stop_event, H_flat):
    """
    Chạy toàn bộ trong process riêng.
    - Load DLL + camera trong process này (không share được qua process).
    - Đọc q từ shared_q (main process ghi sau mỗi getActualQ).
    - Ghi frame mới nhất vào shared memory để main process lấy display.
    """
    # ── Load DLL trong process con ──────────────────────────────
    sys.path.append(PY_API)
    os.add_dll_directory(DLL_PATH)
    os.environ["PATH"] += ";" + DLL_PATH
    WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))

    from dahua_control    import DahuaCamera
    from DetectEllipsoid  import detect_ellipses, ROI_X1, ROI_Y1, ROI_X2, ROI_Y2
    from DetectSquare     import detect_square

    # ── Khởi tạo camera ────────────────────────────────────────
    cam = DahuaCamera(index=0)
    if not cam.open():
        print("[Vision] Không mở được camera!")
        return

    # ── Attach shared memory frame ──────────────────────────────
    frame_shm = shm.SharedMemory(name=shm_name)
    frame_buf  = np.ndarray(
        (FRAME_H, FRAME_W, FRAME_C), dtype=np.uint8, buffer=frame_shm.buf
    )

    # ── Khôi phục H từ flat array ───────────────────────────────
    H = np.array(H_flat, dtype=np.float64).reshape(3, 3)

    # ── Cửa sổ hiển thị thuộc về process này ───────────────────
    cv2.namedWindow("Vision", cv2.WINDOW_NORMAL)
    cv2.namedWindow("Thresh", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Vision", 900, 600)
    cv2.resizeWindow("Thresh", 900, 600)

    print("[Vision] Process started.")

    while not stop_event.is_set():
        t_vis = time.time()

        frame = cam.read()
        if frame is None:
            time.sleep(0.005)
            continue

        display = frame.copy()

        # Đọc q từ shared Array (main process ghi liên tục)
        q_snap = list(shared_q[:])

        # Detection
        sq          = detect_square(display, H)
        el, thresh  = detect_ellipses(frame, H, q_snap)

        cv2.rectangle(display,
                      (ROI_X1, ROI_Y1), (ROI_X2, ROI_Y2),
                      (255, 0, 0), 2)

        # Vẽ obstacle lên display
        for idx, obs in enumerate(el):
            x_c, z_c, a_m, b_m, ell_full = obs
            cv2.ellipse(display, ell_full, (0, 255, 0), 2)
            cx_e, cy_e = ell_full[0]
            cv2.putText(display,
                        f"OBS{idx+1}:({x_c:.3f},{z_c:.3f})",
                        (int(cx_e)-60, int(cy_e)-20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)

        # Ghi frame vào shared memory để main đọc nếu cần
        np.copyto(frame_buf, display)

        # ── Gửi kết quả sang main  (chỉ giữ GIÁ TRỊ MỚI NHẤT) ──
        # Drain old result trước để không piling up
        try:
            result_queue.get_nowait()
        except Exception:
            pass
        try:
            result_queue.put_nowait((el, sq))
        except Exception:
            pass

        # Hiển thị tại process này
        cv2.imshow("Vision", display)
        if thresh is not None:
            cv2.imshow("Thresh", thresh)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            stop_event.set()
            break

        # Pace vision loop
        elapsed = time.time() - t_vis
        time.sleep(max(0.0, VISION_DT - elapsed))

    cam.close()
    frame_shm.close()
    cv2.destroyAllWindows()
    print("[Vision] Process stopped.")


# ================================================================
#  MAIN PROCESS
# ================================================================
def main():
    # ── RTDE ────────────────────────────────────────────────────
    from rtde_receive import RTDEReceiveInterface
    from rtde_control import RTDEControlInterface
    import ki_urdf as kinematic

    sys.path.append(PY_API)
    os.add_dll_directory(DLL_PATH)
    os.environ["PATH"] += ";" + DLL_PATH
    WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))

    try:
        rtde_r = RTDEReceiveInterface(IP)
        rtde_c = RTDEControlInterface(IP)
        print("[Main] Kết nối Robot thành công!")
    except Exception as e:
        print(f"[Main] Lỗi kết nối Robot: {e}")
        return

    # ── Shared memory cho frame display ─────────────────────────
    frame_shm = shm.SharedMemory(create=True, size=FRAME_BYTES)
    print(f"[Main] Shared memory '{frame_shm.name}' ({FRAME_BYTES/1e6:.1f} MB) OK")

    # ── Calibration ─────────────────────────────────────────────
    pts_img = np.array([
        [817, 548], [1164, 548], [1164, 395],
        [974, 690], [686, 692], [687, 468]
    ], dtype=np.float32)
    pts_robot = np.array([
        [-0.379, 0.298], [-0.224, 0.298], [-0.224, 0.366],
        [-0.309, 0.234], [-0.4396, 0.234], [-0.439, 0.335]
    ], dtype=np.float32)
    H, _ = cv2.findHomography(pts_img, pts_robot)

    # ── Giao tiếp với Vision process ────────────────────────────
    shared_q     = mp.Array('d', 6)          # q ghi bởi main, đọc bởi vision
    result_queue = mp.Queue(maxsize=1)        # latest-only semantics
    stop_event   = mp.Event()

    vis_proc = mp.Process(
        target=vision_process_fn,
        args=(shared_q, frame_shm.name, result_queue, stop_event,
              H.flatten().tolist()),
        daemon=True
    )
    vis_proc.start()
    print("[Main] Vision process PID:", vis_proc.pid)

    # ── Log async ────────────────────────────────────────────────
    folder = "logs_jck"
    os.makedirs(folder, exist_ok=True)
    log_idx = 1
    while os.path.exists(os.path.join(folder, f"obs_{log_idx}.csv")):
        log_idx += 1
    filename = os.path.join(folder, f"obs_{log_idx}.csv")

    BATCH_SIZE = 25
    log_queue  = queue.Queue(maxsize=500)
    _log_stop  = threading.Event()

    def _log_writer():
        with open(filename, "w", buffering=1 << 16) as f:
            f.write(
                "timestamp,"
                "actual_TCP_pose_0,actual_TCP_pose_1,actual_TCP_pose_2,"
                "actual_TCP_pose_3,actual_TCP_pose_4,actual_TCP_pose_5,"
                "actual_TCP_speed_0,actual_TCP_speed_1,actual_TCP_speed_2,"
                "actual_TCP_speed_3,actual_TCP_speed_4,actual_TCP_speed_5,"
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

    # ── Home ─────────────────────────────────────────────────────
    home_q = np.deg2rad([-179.40, -42.14, -132.36, -92.97, 89.72, 0]).tolist()
    print("[Main] Moving to home position...")
    rtde_c.moveJ(home_q, 0.5, 1.0)
    time.sleep(2)
    print("[Main] Start control loop 50 Hz")

    # ── Control param ────────────────────────────────────────────
    theta_min = np.array([-2*np.pi]*6)
    theta_max = np.array([ 2*np.pi]*6)
    lamda = 1;  gamma = 15; eta = 1;  mu = 8
    ai    = 10; beta  = 0.9; sigma = 0.1
    Ki    = np.diag([1,1,1,1,1,3])
    K     = np.eye(6)
    safety_margin = 0.03
    vmax  = 0.3

    def jointMapping(q_v):
        exp_term = np.clip(np.exp(-lamda*q_v), 1e-9, 1e9)
        th       = (theta_max - theta_min)/(1+exp_term) + theta_min
        dg       = np.clip(
            lamda*(theta_max-theta_min)*exp_term/((1+exp_term)**2), 1e-9, None
        )
        return th, np.diag(dg)

    def highLevelController(x, theta, target, obs_list, axes_list):
        theta_safe = np.clip(theta, theta_min+1e-6, theta_max-1e-6)
        ratio      = (theta_max-theta_min)/(theta_safe-theta_min)
        q_virtual  = -np.log(np.maximum(ratio-1, 1e-9))/lamda
        e          = (np.array([x[0], x[2]])-np.array([target[0], target[2]])).reshape(1,-1)
        p, Jp, _, _ = kinematic.JointKinematics(theta)
        Jv         = Jp[[0,2],:,5]
        A_task     = gamma * e @ Jv
        B          = 0.0
        A_obs      = np.zeros((1,6))

        for obs_pos, axes in zip(obs_list, axes_list):
            xobs   = np.array([obs_pos[0], obs_pos[2]])
            R1     = axes[0]
            alpha  = np.exp(-(1.5*R1)**2 + R1**2) / beta
            dv     = (np.array([x[0],x[2]])-xobs).reshape(1,-1)
            d_iobs = (dv @ dv.T).item()
            dist   = np.sqrt(d_iobs)
            d_i    = np.exp(-(d_iobs-R1**2)/sigma)
            et     = np.exp(-mu*(d_i-alpha))
            aii    = ai*mu*et/(1+et)**2
            A_obs += (aii * d_i * dv @ Jv) @ Ki
            B     += (aii * d_i * dv @ np.zeros((2,1))).item()
            if dist < R1:       print("\n COLLISION!")
            elif dist < 1.5*R1: print("\n NEAR OBSTACLE")

        A     = (A_task - A_obs).reshape(1,-1)
        Aplus = np.zeros((6,1)) if (A @ A.T).item() < 1e-6 \
                else A.T / ((A @ A.T).item() + 1e-3)
        rhs   = -eta*A.T - Aplus*B
        _, Jg = jointMapping(q_virtual)
        if np.any(np.isnan(Jg)) or np.any(np.isinf(Jg)):
            return np.zeros((6,1)), np.zeros((6,1)), p
        qdot_v       = K @ np.linalg.pinv(Jg) @ rhs
        qdot_v[[0,4,5]] = 0
        return qdot_v, Jg @ qdot_v, p

    # ── Tracking state ───────────────────────────────────────────
    prev_obs1 = prev_obs2 = None
    miss1 = miss2 = 0
    MISS_LIMIT = 5
    last_target = None; lost_count = 0; MAX_LOST = 15

    # Cache vision result (dùng khi queue trống)
    cached_ellipses = []
    cached_square   = None

    def update_obstacle_ids(ellipse_list):
        nonlocal prev_obs1, prev_obs2, miss1, miss2
        new1 = new2 = None; used = set()

        if prev_obs1 is not None and ellipse_list:
            dists = [(np.linalg.norm(np.array(prev_obs1[:2])-np.array(e[:2])), i)
                     for i, e in enumerate(ellipse_list)]
            d, idx = min(dists); new1 = ellipse_list[idx]; used.add(idx); miss1 = 0
        else:
            miss1 += 1

        if prev_obs2 is not None:
            rem = [(np.linalg.norm(np.array(prev_obs2[:2])-np.array(e[:2])), i)
                   for i, e in enumerate(ellipse_list) if i not in used]
            if rem:
                d, idx = min(rem); new2 = ellipse_list[idx]; used.add(idx); miss2 = 0
            else:
                miss2 += 1
        else:
            miss2 += 1

        leftover = [ellipse_list[i] for i in range(len(ellipse_list)) if i not in used]
        if new1 is None and leftover: new1 = leftover.pop(0); miss1 = 0
        if new2 is None and leftover: new2 = leftover.pop(0); miss2 = 0

        if miss1 > MISS_LIMIT: new1 = None
        if miss2 > MISS_LIMIT: new2 = None
        prev_obs1 = new1; prev_obs2 = new2
        return [o for o in [new1, new2] if o is not None]

    # ── Chờ vision process có frame đầu ─────────────────────────
    time.sleep(0.5)

    # ── Control loop ─────────────────────────────────────────────
    step_count = 0
    rtde_c.setWatchdog(0.2)

    try:
        while not stop_event.is_set():
            t_start    = rtde_c.initPeriod()
            start_time = time.time()
            step_count += 1

            # ── Đọc q (1 lần) ────────────────────────────────────
            q     = rtde_r.getActualQ()
            tcp   = rtde_r.getActualTCPPose()
            x_now = np.array(tcp[:3])
            theta = np.array(q)

            # Ghi q sang vision process (non-blocking write vào Array)
            shared_q[:] = q

            # ── Lấy kết quả vision mới nhất (không block) ────────
            try:
                cached_ellipses, cached_square = result_queue.get_nowait()
            except Exception:
                pass   # dùng cache cũ

            square_data = cached_square
            ellipses    = cached_ellipses

            # ── Target ───────────────────────────────────────────
            target = None
            if square_data is not None:
                x_sq, z_sq  = square_data[1], square_data[2]
                target       = np.array([x_sq, 0.110, z_sq + 0.015])
                last_target  = target.copy()
                lost_count   = 0
            else:
                lost_count += 1
                if lost_count <= MAX_LOST and last_target is not None:
                    target = last_target.copy()
                # else target stays None

            if target is None:
                rtde_c.speedJ([0]*6, acceleration=0.1, time=CTRL_DT)
                rtde_c.waitPeriod(t_start)
                rtde_c.kickWatchdog()
                continue

            # ── Obstacle tracking ─────────────────────────────────
            tracked     = update_obstacle_ids(ellipses)
            obs_list    = []
            axes_list   = []
            obs1_x = obs1_z = obs1_a = obs1_b = 0.0
            obs2_x = obs2_z = obs2_a = obs2_b = 0.0

            for idx, obs in enumerate(tracked):
                x_c, z_c, a_m, b_m, _ = obs
                obs_list.append(np.array([x_c, 0.110, z_c]))
                axes_list.append(np.array([a_m+safety_margin]*2 + [b_m+safety_margin]))

            if len(tracked) >= 1:
                obs1_x,obs1_z,obs1_a,obs1_b = tracked[0][:4]
            if len(tracked) >= 2:
                obs2_x,obs2_z,obs2_a,obs2_b = tracked[1][:4]

            # ── Controller ───────────────────────────────────────
            try:
                qdot_v, theta_dot, p = highLevelController(
                    x_now, theta, target, obs_list, axes_list
                )
            except Exception as ex:
                print("\n[Main] Controller ERROR:", ex)
                break

            if np.any(np.isnan(theta_dot)) or np.any(np.isinf(theta_dot)):
                print("\n[Main] NaN → STOP")
                break

            theta_dot = vmax * np.tanh(theta_dot / vmax)

            # ── Stop check ───────────────────────────────────────
            dist = np.linalg.norm(x_now - target)
            if dist < 0.01:
                print(f"\n[Main] Reached! pos={x_now.round(4)} t={step_count*CTRL_DT:.2f}s")
                rtde_c.speedJ([0]*6, acceleration=0.1, time=CTRL_DT)
                rtde_c.waitPeriod(t_start)
                rtde_c.kickWatchdog()
                continue

            # ── Send ─────────────────────────────────────────────
            rtde_c.speedJ(theta_dot.flatten().tolist(), acceleration=0.1, time=CTRL_DT)

            # ── Log async ─────────────────────────────────────────
            tcp_speed = rtde_r.getActualTCPSpeed()
            t_now     = time.time() - t0
            line      = (
                f"{t_now:.4f},"
                f"{tcp[0]:.6f},{tcp[1]:.6f},{tcp[2]:.6f},"
                f"{tcp[3]:.6f},{tcp[4]:.6f},{tcp[5]:.6f},"
                f"{tcp_speed[0]:.6f},{tcp_speed[1]:.6f},{tcp_speed[2]:.6f},"
                f"{tcp_speed[3]:.6f},{tcp_speed[4]:.6f},{tcp_speed[5]:.6f},"
                f"{target[0]:.6f},{target[2]:.6f},"
                f"{obs1_x:.6f},{obs1_z:.6f},{obs1_a:.6f},{obs1_b:.6f},"
                f"{obs2_x:.6f},{obs2_z:.6f},{obs2_a:.6f},{obs2_b:.6f}\n"
            )
            try:
                log_queue.put_nowait(line)
            except queue.Full:
                pass

            # ── Diagnostics ───────────────────────────────────────
            if step_count % 50 == 0:
                loop_ms = (time.time() - start_time) * 1000
                print(f"  [diag] loop={loop_ms:.1f}ms  dist={dist:.4f}  "
                      f"v={theta_dot.flatten().round(3)}")

            rtde_c.waitPeriod(t_start)
            rtde_c.kickWatchdog()

    except KeyboardInterrupt:
        print("\n[Main] KeyboardInterrupt")

    finally:
        print("\n[Main] Shutting down...")
        stop_event.set()

        # Dừng robot
        try:
            rtde_c.speedJ([0]*6, acceleration=0.1, time=CTRL_DT)
            time.sleep(0.1)
            rtde_c.speedStop()
            rtde_c.stopScript()
        except Exception:
            pass

        # Dừng log writer, flush hết trước khi thoát
        _log_stop.set()
        log_thread.join(timeout=3.0)

        # Dừng vision process
        vis_proc.join(timeout=3.0)
        if vis_proc.is_alive():
            vis_proc.terminate()

        # Giải phóng shared memory
        frame_shm.unlink()
        frame_shm.close()

        print("[Main] Done.")


# ================================================================
#  ENTRY POINT  —  bắt buộc trên Windows (spawn mode)
# ================================================================
if __name__ == "__main__":
    mp.set_start_method("spawn", force=True)   # Windows default, ghi rõ cho rõ ràng
    main()
