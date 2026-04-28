# -- coding: utf-8 --
import cv2
import numpy as np
from dahua_control import DahuaCamera
from rtde_receive import RTDEReceiveInterface

# ================= ROBOT =================
IP = "169.254.200.99"
rtde_r = RTDEReceiveInterface(IP)

# ================= CAMERA =================
cam = DahuaCamera(index=0)
cam.open()

pts_img = []
pts_robot = []
## 2.2 2.2 0
print("=== CALIB MODE ===")
print("Press 's' to save point")
print("Press 'q' to quit")

while True:

    frame = cam.read()
    if frame is None:
        continue

    display = frame.copy()
    cv2.imshow("Calib", display)
    # ===== CLICK POINT =====
    def mouse_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            global cx, cy
            cx, cy = x, y

    cv2.setMouseCallback("Calib", mouse_click)

    try:
        cv2.circle(display, (cx, cy), 5, (0,0,255), -1)
    except:
        pass

    

    key = cv2.waitKey(1) & 0xFF

    # ===== SAVE POINT =====
    if key == ord('s'):
        tcp = rtde_r.getActualTCPPose()

        print("\n--- SAVED POINT ---")
        print("Pixel:", cx, cy)
        print("Robot:", tcp[0], tcp[2])

        pts_img.append([cx, cy])
        pts_robot.append([tcp[0], tcp[2]])

    # ===== QUIT =====
    if key == ord('q'):
        break

cam.close()
cv2.destroyAllWindows()

# ===== COMPUTE H =====
pts_img = np.array(pts_img, dtype=np.float32)
pts_robot = np.array(pts_robot, dtype=np.float32)

H, _ = cv2.findHomography(pts_img, pts_robot, cv2.RANSAC)

print("\n=== FINAL H ===")
print(H)