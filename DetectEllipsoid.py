# -- coding: utf-8 --
"""
DetectEllipsoid.py
Module con: detect vật cản dạng ellipsoid từ camera.
Ảnh camera - xử lý - tìm ellipse - đổi sang tọa độ robot - loại nhiễu - loại link - trả về obstacle sạch
Sử dụng trong mds_main.py

Hàm chính:
    detect_ellipses(frame, H) -> (result, thresh)
        result: list of (x_r, z_r, a_m, b_m, ellipse_full)
            x_r, z_r : toạ độ robot (m)
            a_m      : bán trục lớn (m)
            b_m      : bán trục nhỏ (m)
            ellipse_full : tuple OpenCV ((cx,cy),(MA,ma),angle) toạ độ full frame
        thresh: ảnh nhị phân dùng để debug
"""

import cv2
import numpy as np

# ===== ROI =====
ROI_X1 = 500
ROI_Y1 = 240
ROI_X2 = 1500
ROI_Y2 = 1040
# ================= DH PARAM UR3 =================
link_radius = [
    0.046,  # base - joint1
    0.046,  # joint1 - joint2
    0.0334,  # joint2 - joint3
    0.0278, # joint3 - joint4
    0.0326,  # joint4 - joint5
    0.0318  # joint5 - TCP
]

def dh_transform(a, d, alpha, theta):
    T = np.array([
        [np.cos(theta), -np.sin(theta), 0, a],
        
        [np.sin(theta)*np.cos(alpha), 
         np.cos(theta)*np.cos(alpha), 
         -np.sin(alpha), 
         -np.sin(alpha)*d],
        
        [np.sin(theta)*np.sin(alpha), 
         np.cos(theta)*np.sin(alpha), 
         np.cos(alpha), 
         np.cos(alpha)*d],
        
        [0, 0, 0, 1]
    ])
    return T

def forward_kinematics_ur3(q):

    # ===== DH theo bảng của bạn =====
    d = [0.1519, 0.1198, -0.0925, 0.08535, 0.08535, 0.0819]
    a = [0, 0, 0.24365, 0.21325,  0, 0]
    alpha = [ 0, -np.pi/2, 0, 0, np.pi/2, -np.pi/2]

    # ===== apply offset góc =====
    theta = [
        q[0] + np.pi,   # q1 + 180°
        q[1],
        q[2],
        q[3] + np.pi,   # q4 + 180°
        q[4],
        q[5]
    ]

    T = np.eye(4)
    positions = []

    # base
    positions.append(T[:3, 3].copy())
    #print(f"Joint 0: {positions[-1]}")

    for i in range(6):
        Ti = dh_transform(a[i], d[i], alpha[i], theta[i])
        T = T @ Ti

        pos = T[:3, 3].copy()
        positions.append(pos)

        #print(f"Joint {i+1}: x={pos[0]:.4f}, y={pos[1]:.4f}, z={pos[2]:.4f}")

    return positions

def get_links_2d(joint_positions):
    return [np.array([p[0], p[2]]) for p in joint_positions]

def point_to_segment_distance(p, a, b):
    ap = p - a
    ab = b - a
    t = np.dot(ap, ab) / (np.dot(ab, ab) + 1e-9)
    t = np.clip(t, 0, 1)
    closest = a + t * ab
    return np.linalg.norm(p - closest)

def is_robot_obstacle(x, z, links, link_radius):
    p = np.array([x, z])

    for i in range(len(links)-1):

        dist = point_to_segment_distance(p, links[i], links[i+1])

        if dist < link_radius[i]:
            return True

    return False

def detect_ellipses(frame, H, q):
    """
    Detect vật cản dạng ellipse trong frame.

    Args:
        frame : ảnh BGR từ camera (full resolution)
        H     : ma trận homography pixel -> toạ độ robot (m)
        q     : góc khớp để tính vị trí joint 

    Returns:
        result : list of (x_r, z_r, a_m, b_m, ellipse_full)
        thresh : ảnh nhị phân debug (full size, cùng shape với frame[:,:,0])
    """

    # ===== CẮT ROI =====
    roi = frame[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2]

    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) #bỏ màu chỉ giữ độ sáng

    clahe = cv2.createCLAHE(2.0, (15, 15)) #tăng tương phản
    gray = clahe.apply(gray)

    blur = cv2.GaussianBlur(gray, (9, 9), 0) #giảm noise

    thresh_roi = cv2.adaptiveThreshold(     #chuyển thành ảnh trắng đen 
        blur, 255,
        cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        cv2.THRESH_BINARY_INV,
        41, 9                                #tự tính threshold dựa trên vùng lân cận 41x41, trừ đi 9 để điều chỉnh độ nhạy
    ) #xám -> nhị phân (đen, trắng)

    kernel = np.ones((3, 3), np.uint8)
    thresh_roi = cv2.morphologyEx(thresh_roi, cv2.MORPH_OPEN, kernel) #xóa nhiễu nhỏ
    thresh_roi = cv2.morphologyEx(thresh_roi, cv2.MORPH_CLOSE, kernel) # lấp kín vật

    contours, _ = cv2.findContours(
        thresh_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    ) #tìm tất cả vùng trắng lấy biên ngoài cùng bỏ lỗ bên trong, nén số điểm contour 
    #danh sách các đường viền của vật thể

    result = []
    margin = 20
    
    joint_pos = forward_kinematics_ur3(q)
    links = get_links_2d(joint_pos)

    for cnt in contours:

        if len(cnt) < 5:
            continue

        if cv2.contourArea(cnt) < 1500:
            continue

        # ===== CHECK SOLIDITY =====
        area = cv2.contourArea(cnt)
        hull = cv2.convexHull(cnt)
        hull_area = cv2.contourArea(hull)

        if hull_area == 0:
            continue

        solidity = area / hull_area

        if solidity < 0.6:
            continue

        ellipse = cv2.fitEllipse(cnt) #tìm elip quannh contour
        (cx, cy), (MA, ma), angle = ellipse

        if ma == 0:
            continue

        ratio = MA / ma
        if ratio > 3.0:
            continue

        # ===== BỎ QUA ELLIPSE CHẠM BIÊN ROI =====
        if (cx < margin or cx > (ROI_X2 - ROI_X1 - margin) or
                cy < margin or cy > (ROI_Y2 - ROI_Y1 - margin)):
            continue

        # ===== FIX COORD VỀ FULL FRAME =====
        cx_full = cx + ROI_X1
        cy_full = cy + ROI_Y1

        #bán kính trục
        a_px = MA / 2
        b_px = ma / 2

        # ===== TRANSFORM: pixel -> robot (m) =====
        # tâm
        pt = np.array([[[cx_full, cy_full]]], dtype=np.float32)
        x_r, z_r = cv2.perspectiveTransform(pt, H)[0][0]

        # bán trục a (ngang)
        pt_a = np.array([[[cx_full + a_px, cy_full]]], dtype=np.float32)
        x_a, z_a = cv2.perspectiveTransform(pt_a, H)[0][0]
        a_m = np.linalg.norm([x_a - x_r, z_a - z_r])

        # bán trục b (dọc)
        pt_b = np.array([[[cx_full, cy_full + b_px]]], dtype=np.float32)
        x_b, z_b = cv2.perspectiveTransform(pt_b, H)[0][0]
        b_m = np.linalg.norm([x_b - x_r, z_b - z_r])

        if a_m < 0.01 or b_m < 0.01:
            continue

        # ellipse_full dùng toạ độ full frame để vẽ lên display
        ellipse_full = ((cx_full, cy_full), (MA, ma), angle)
        # ===== CHECK LINK =====
        
        if is_robot_obstacle(x_r, z_r, links, link_radius):
            continue

        result.append((x_r, z_r, a_m, b_m, ellipse_full))

    # ===== DỰNG THRESH FULL FRAME ĐỂ DEBUG =====
    thresh_full = np.zeros_like(frame[:, :, 0])
    thresh_full[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2] = thresh_roi

    return result, thresh_full
