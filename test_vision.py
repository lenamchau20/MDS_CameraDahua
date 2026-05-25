# -- coding: utf-8 --
"""
============================================================
    test_vision_robot_radius.py
    Hiển thị:
    - Camera
    - ROI
    - Ellipse detect
    - Vùng an toàn robot
    - HÌNH TRÒN BAO JOINT
============================================================
"""

from rtde_receive import RTDEReceiveInterface
import numpy as np
import time
import cv2
import threading
import os
import sys
from ctypes import WinDLL

from DetectElip_new1605 import (
    detect_ellipses,
    forward_kinematics_ur3,
    get_links_2d,
    link_radius,
    joint_radius
)

# =========================================================
# CAMERA SDK
# =========================================================
SDK_ROOT = r"C:\Program Files\HuarayTech\MV Viewer"

PY_API = os.path.join(
    SDK_ROOT,
    r"Development\Samples\Python\IMV\Common"
)

DLL_PATH = os.path.join(
    SDK_ROOT,
    r"Application\x64"
)

sys.path.append(PY_API)

if sys.version_info >= (3, 8):
    os.add_dll_directory(DLL_PATH)

os.environ["PATH"] += ";" + DLL_PATH

try:

    WinDLL(os.path.join(DLL_PATH, "MVSDKmd.dll"))

    print("Load DLL Camera OK")

except Exception as e:

    print("DLL ERROR:", e)

from dahua_control import DahuaCamera

# =========================================================
# ROBOT
# =========================================================
IP = "169.254.200.99"

try:

    rtde_r = RTDEReceiveInterface(IP)

    print("RTDE Connected")

except Exception as e:

    print("RTDE ERROR:", e)
    exit()

# =========================================================
# CAMERA
# =========================================================
cam = DahuaCamera(index=0)

if not cam.open():

    print("Cannot open camera")
    exit()

# =========================================================
# ROI
# =========================================================
ROI_X1 = 500
ROI_Y1 = 240
ROI_X2 = 1500
ROI_Y2 = 1040

# =========================================================
# HOMOGRAPHY
# =========================================================
pts_img = np.array([
    [995, 600],
    [696, 600],
    [733, 1025],
    [998, 1025],
    [1027, 904],
    [805, 904]
], dtype=np.float32)

pts_robot = np.array([
    [-0.312, 0.270],
    [-0.446, 0.270],
    [-0.426, 0.080],
    [-0.31, 0.080],
    [-0.297, 0.130],
    [-0.395, 0.130]
], dtype=np.float32)

H, _ = cv2.findHomography(
    pts_img,
    pts_robot
)

_, H_inv = cv2.invert(H)

# =========================================================
# DRAW ROBOT
# =========================================================
def draw_robot_safety_zones(image, q):

    try:

        joint_pos = forward_kinematics_ur3(q)

    except Exception as e:

        print("FK ERROR:", e)
        return

    links_robot = get_links_2d(joint_pos)

    pts_pixel = []

    # =====================================================
    # ROBOT METER -> PIXEL
    # =====================================================
    for p in links_robot:

        pt_m = np.array(
            [[[p[0], p[1]]]],
            dtype=np.float32
        )

        pt_px = cv2.perspectiveTransform(
            pt_m,
            H_inv
        )[0][0]

        pts_pixel.append(
            (int(pt_px[0]), int(pt_px[1]))
        )

    # =====================================================
    # SCALE METER -> PIXEL
    # =====================================================
    test_pt1 = np.array(
        [[[links_robot[0][0], links_robot[0][1]]]],
        dtype=np.float32
    )

    test_pt2 = np.array(
        [[[links_robot[0][0] + 0.05,
           links_robot[0][1]]]],
        dtype=np.float32
    )

    px1 = cv2.perspectiveTransform(
        test_pt1,
        H_inv
    )[0][0]

    px2 = cv2.perspectiveTransform(
        test_pt2,
        H_inv
    )[0][0]

    meter_to_pixel_ratio = (
        np.linalg.norm(px1 - px2) / 0.05
    )

    # =====================================================
    # DRAW LINKS
    # =====================================================
    for i in range(len(pts_pixel)-1):

        p1 = pts_pixel[i]
        p2 = pts_pixel[i+1]

        r_px = max(
            1,
            int(link_radius[i] * meter_to_pixel_ratio)
        )

        # vùng đỏ capsule
        cv2.line(
            image,
            p1,
            p2,
            (0, 0, 255),
            r_px * 2,
            lineType=cv2.LINE_AA
        )

        cv2.circle(
            image,
            p1,
            r_px,
            (0, 0, 255),
            -1
        )

        cv2.circle(
            image,
            p2,
            r_px,
            (0, 0, 255),
            -1
        )

    # =====================================================
    # DRAW JOINT CIRCLE
    # =====================================================
    for i, p in enumerate(pts_pixel):

        jr_px = max(
            1,
            int(joint_radius[i] * meter_to_pixel_ratio)
        )

        # vòng tròn joint
        cv2.circle(
            image,
            p,
            jr_px,
            (255, 0, 255),
            2
        )

        # tâm joint
        cv2.circle(
            image,
            p,
            4,
            (0, 255, 255),
            -1
        )

        cv2.putText(
            image,
            f"J{i}",
            (p[0] + 8, p[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1
        )

    # =====================================================
    # DRAW SKELETON
    # =====================================================
    for i in range(len(pts_pixel)-1):

        p1 = pts_pixel[i]
        p2 = pts_pixel[i+1]

        cv2.line(
            image,
            p1,
            p2,
            (255, 255, 255),
            2
        )

# =========================================================
# THREAD DATA
# =========================================================
_vision_data = {
    "display": None,
    "thresh": None,
    "ellipses": []
}

_lock = threading.Lock()

_stop_event = threading.Event()

# =========================================================
# VISION THREAD
# =========================================================
def vision_worker():

    print("Vision thread running...")

    while not _stop_event.is_set():

        t_start = time.time()

        frame = cam.read()

        if frame is None:
            continue

        if frame.size == 0:
            continue

        display = frame.copy()

        # =================================================
        # GET ROBOT Q
        # =================================================
        try:

            q_now = rtde_r.getActualQ()

            if q_now is None:
                continue

            if len(q_now) != 6:
                continue

        except Exception as e:

            print("RTDE ERROR:", e)
            continue

        # =================================================
        # DETECT
        # =================================================
        ellipses, thresh = detect_ellipses(
            frame,
            H,
            q_now
        )

        # =================================================
        # DRAW ROBOT
        # =================================================
        overlay = display.copy()

        draw_robot_safety_zones(
            overlay,
            q_now
        )

        cv2.addWeighted(
            overlay,
            0.4,
            display,
            0.6,
            0,
            display
        )

        # =================================================
        # ROI
        # =================================================
        cv2.rectangle(
            display,
            (ROI_X1, ROI_Y1),
            (ROI_X2, ROI_Y2),
            (255, 0, 0),
            2
        )

        # =================================================
        # DRAW ELLIPSE
        # =================================================
        for idx, obs in enumerate(ellipses):

            _, _, _, _, ellipse_full = obs

            cv2.ellipse(
                display,
                ellipse_full,
                (0, 255, 0),
                2
            )

            cx = int(ellipse_full[0][0])
            cy = int(ellipse_full[0][1])

            cv2.putText(
                display,
                f"OBS_{idx+1}",
                (cx - 30, cy - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2
            )

        # =================================================
        # SHARE DATA
        # =================================================
        with _lock:

            _vision_data["display"] = display
            _vision_data["thresh"] = thresh
            _vision_data["ellipses"] = ellipses

        elapsed = time.time() - t_start

        time.sleep(max(0.001, 0.04 - elapsed))

# =========================================================
# MAIN
# =========================================================
if __name__ == "__main__":

    cv2.namedWindow(
        "Robot Safety",
        cv2.WINDOW_NORMAL
    )

    cv2.namedWindow(
        "Thresh",
        cv2.WINDOW_NORMAL
    )

    cv2.resizeWindow(
        "Robot Safety",
        1200,
        800
    )

    cv2.resizeWindow(
        "Thresh",
        640,
        480
    )

    vis_thread = threading.Thread(
        target=vision_worker,
        daemon=True
    )

    vis_thread.start()

    print("Press Q to quit")

    try:

        while True:

            with _lock:

                disp = _vision_data["display"]
                thresh = _vision_data["thresh"]

            if disp is not None:
                cv2.imshow("Robot Safety", disp)

            if thresh is not None:
                cv2.imshow("Thresh", thresh)

            if cv2.waitKey(20) & 0xFF == ord('q'):
                break

    except KeyboardInterrupt:

        print("STOP")

    finally:

        _stop_event.set()

        vis_thread.join(timeout=2.0)

        cam.close()

        cv2.destroyAllWindows()

        print("System Closed")
