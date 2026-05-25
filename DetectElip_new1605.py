# -- coding: utf-8 --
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
joint_radius = [
    0.05,   # base
    0.05,   # joint1
    0.04,   # joint2
    0.035,  # joint3
    0.03,   # joint4
    0.025,  # joint5
    0.0    # TCP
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

# def is_robot_obstacle(x, z, links, link_radius):
#     p = np.array([x, z])

#     for i in range(len(links)-1):

#         dist = point_to_segment_distance(p, links[i], links[i+1])

#         if dist < link_radius[i]:
#             return True

#     return False
def is_robot_obstacle(x, z, links, link_radius, joint_radius):
    """
    Kiểm tra xem một điểm tọa độ (x, z) có nằm đè lên thân robot (link) 
    hoặc nằm trong vùng bảo vệ hình tròn của các khớp (joint) hay không.
    """
    p = np.array([x, z])

    # 1. KIỂM TRA VA CHẠM VỚI CÁC HÌNH TRÒN BAO QUANH KHỚP (JOINTS)
    for i, j_pos in enumerate(links):
        dist_to_joint = np.linalg.norm(p - j_pos)
        if dist_to_joint < joint_radius[i]:
            return True  # Điểm này thuộc vùng khớp robot -> Loại bỏ, không nhận lầm elip

    # 2. KIỂM TRA VA CHẠM VỚI ĐOẠN THẲNG THÂN ROBOT (LINKS)
    for i in range(len(links) - 1):
        dist_to_link = point_to_segment_distance(p, links[i], links[i+1])
        if dist_to_link < link_radius[i]:
            return True  # Điểm này thuộc thân robot -> Loại bỏ, không nhận lầm elip

    return False
def detect_ellipses(frame, H, q):
    # ===== CẮT ROI =====
    roi = frame[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2]
    #----------------------KA-------------------------
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(2.0, (20, 20)) #tăng tương phản
    gray = clahe.apply(gray)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, thresh_roi = cv2.threshold(blur, 45, 255, cv2.THRESH_BINARY_INV)
    #----------------------KA-------------------------
    kernel = np.ones((3, 3), np.uint8)
    thresh_roi = cv2.morphologyEx(thresh_roi, cv2.MORPH_OPEN, kernel) #xóa nhiễu nhỏ
    thresh_roi = cv2.morphologyEx(thresh_roi, cv2.MORPH_CLOSE, kernel) # lấp kín vật

    contours, _ = cv2.findContours(thresh_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE ) #tìm tất cả vùng trắng lấy biên ngoài cùng bỏ lỗ bên trong, nén số điểm contour 
    #danh sách các đường viền của vật thể

    result = []
    margin = 20
    
    joint_pos = forward_kinematics_ur3(q)
    links = get_links_2d(joint_pos)

    for cnt in contours:

        if len(cnt) < 5:
            continue
        
        area = cv2.contourArea(cnt)
        if area < 1500:
            continue

        # ===== CHECK SOLIDITY =====
        hull = cv2.convexHull(cnt)
        hull_area = cv2.contourArea(hull)

        if hull_area == 0:
            continue

        solidity = area / hull_area

        if solidity < 0.8:
            continue
        # ===== LẤY HÌNH CHỮ NHẬT BAO QUANH NHỎ NHẤT =====
        rect = cv2.minAreaRect(cnt)
        (cx, cy), (w, h), angle = rect

        if w == 0 or h == 0:
            continue
        # ===== PHÂN LOẠI HÌNH DÁNG: TRÒN vs CHỮ NHẬT =====
        # Tìm hình tròn nhỏ nhất bao quanh vật thể
        _, radius = cv2.minEnclosingCircle(cnt)
        circle_area = np.pi * (radius ** 2)
        
        # Tính tỷ lệ: Diện tích vật thể / Diện tích hình tròn ngoại tiếp
        circle_ratio = area / circle_area if circle_area > 0 else 0

        # Nếu tỷ lệ > 0.82 -> Vật cản là hình tròn/cầu
        # Nếu tỷ lệ < 0.82 -> Vật cản là hình chữ nhật/vuông (vuông = ~0.63)
        if circle_ratio > 0.85:
            MA = w
            ma = h
        else:
            MA = w * np.sqrt(2)
            ma = h * np.sqrt(2)

        ratio = max(MA, ma) / min(MA, ma)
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
        
        if is_robot_obstacle(x_r, z_r, links, link_radius, joint_radius):
            continue

        result.append((x_r, z_r, a_m, b_m, ellipse_full))

    # ===== DỰNG THRESH FULL FRAME ĐỂ DEBUG =====
    thresh_full = np.zeros_like(frame[:, :, 0])
    thresh_full[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2] = thresh_roi

    return result, thresh_full
