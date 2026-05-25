import cv2
import numpy as np

cx_old, cy_old = None, None

# ==== check vuông góc =====
def angle_cos(p0, p1, p2):
    d1 = p0 - p1
    d2 = p2 - p1
    return abs(np.dot(d1, d2) / (np.linalg.norm(d1)*np.linalg.norm(d2)+1e-6))
# =================== DETECT SQUARE =======================
def detect_square(frame, H):
    """
    global cx_old, cy_old
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(15,15))
    gray = clahe.apply(gray)
    blur = cv2.GaussianBlur(gray,(5,5),0)
    thresh = cv2.adaptiveThreshold(
        blur,255,
        cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        cv2.THRESH_BINARY_INV,
        19,5
    )
    kernel = np.ones((5,5),np.uint8)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE) # tìm contours
    """
#--------------------------KA---------------------------------------------
    global cx_old, cy_old
    
    # 1. Chuyển hệ màu
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    # 2. Làm mờ nhẹ để khử nhiễu hột (Gaussian 5x5 là đủ cho camera công nghiệp)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    
    # 3. Phân ngưỡng CỐ ĐỊNH (Hard Threshold)
    # Vì bạn đã khảo sát: vật < 20, nền > 100.s
    _, thresh = cv2.threshold(blur, 45, 255, cv2.THRESH_BINARY_INV)

    # 4. Xử lý hình thái học (Morphology)
    # Dùng kernel nhỏ (3x3) để KHÔNG làm bo tròn mất 4 góc của hình vuông
    kernel = np.ones((3, 3), np.uint8)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)
    
    # 5. Tìm Contours
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    # ===========================TÌM SQUARE TỐT NHẤT==========================
    best_score = -1
    best_data = None
    for cnt in contours:
        
        area = cv2.contourArea(cnt)
        if not (500 < area < 2000):
            continue
        # ===== CHECK SOLIDITY =====
        area = cv2.contourArea(cnt)
        hull = cv2.convexHull(cnt)
        hull_area = cv2.contourArea(hull)
        if hull_area == 0:
            continue
        solidity = area / hull_area
        if solidity < 0.8:
            continue
            
        peri = cv2.arcLength(cnt, True)
        approx = cv2.approxPolyDP(cnt, 0.03 * peri, True)

        if len(approx) != 4: # là hình có 4 điểm
            continue

        if not cv2.isContourConvex(approx): # tứ giác lồi
            continue

        pts = approx.reshape(4, 2)

        # ===== CHECK GÓC VUÔNG =====
        max_cos = 0
        for i in range(4):
            cosv = angle_cos(
                pts[i],
                pts[(i + 1) % 4],
                pts[(i + 2) % 4]
            )
            max_cos = max(max_cos, cosv)

        if max_cos > 0.3: # càng vuông càng gần 0
            continue

        # ===== SORT 4 GÓC =====
        pts = pts[np.argsort(pts[:, 0])]
        left, right = pts[:2], pts[2:]

        left = left[np.argsort(left[:, 1])]
        right = right[np.argsort(right[:, 1])]

        (tl, bl), (tr, br) = left, right

        width = np.linalg.norm(tr - tl)
        height = np.linalg.norm(bl - tl)

        if height == 0:
            continue

        ratio = width / height

        if not (0.8 < ratio < 1.2): # rút lại cho gần 1
            continue

        # ===== CENTROID =====
        M = cv2.moments(cnt)
        if M["m00"] == 0:
            continue

        cx = int(M["m10"] / M["m00"])   # m00 số px     #m10 tổng x của các px tròng vùng
        cy = int(M["m01"] / M["m00"])   # m01 tổng y của các px trong vùng

        # ===== SCORE =====
        score = area

        # gần vị trí cũ => ưu tiên mạnh
        if cx_old is not None:
            dist = np.hypot(cx - cx_old, cy - cy_old)

            score += max(0, 600 - dist * 5)

            if dist < 30:
                score += 500

        # tỷ lệ càng gần vuông càng tốt
        score += 200 - abs(ratio - 1) * 300

        if score > best_score:
            best_score = score
            best_data = (cnt, approx, cx, cy, tl, tr, br, bl)

    # =========================KHÔNG TÌM THẤY============================
    if best_data is None:
        return None
    cnt, approx, cx, cy, tl, tr, br, bl = best_data
    
    # ============================ SMOOTH CENTER=========================
    if cx_old is None:
        cx_s, cy_s = cx, cy
    else:
        dx = abs(cx - cx_old)
        dy = abs(cy - cy_old)
        speed = dx + dy

        if speed < 5:
            alpha = 0.8
        elif speed < 20:
            alpha = 0.6
        else:
            alpha = 0.3

        cx_s = int(alpha * cx_old + (1 - alpha) * cx)
        cy_s = int(alpha * cy_old + (1 - alpha) * cy)

    cx_old, cy_old = cx_s, cy_s

    # ===========================PIXEL -> ROBOT==========================
    pt = np.array([[[cx_s, cy_s]]], dtype=np.float32)
    x_r, y_r = cv2.perspectiveTransform(pt, H)[0][0]

    # ==========================TÍNH CẠNH (m)==========================
    edges_sq = [(tl, tr), (tr, br), (br, bl), (bl, tl)]
    lengths = []

    for p1, p2 in edges_sq:
        r1 = cv2.perspectiveTransform(
            np.array([[[*p1]]], dtype=np.float32), H
        )[0][0]

        r2 = cv2.perspectiveTransform(
            np.array([[[*p2]]], dtype=np.float32), H
        )[0][0]

        lengths.append(np.linalg.norm(r2 - r1))

    side_m = np.mean(lengths)

    # ====================== DRAW =========================
    cv2.drawContours(frame, [approx], -1, (0, 255, 0), 2)
    cv2.circle(frame, (cx_s, cy_s), 5, (0, 0, 255), -1)

    cv2.putText(
        frame,
        f"SQUARE ({x_r:.3f},{y_r:.3f})",
        (cx_s - 70, cy_s - 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0),
        2
    )

    cv2.putText(
        frame,
        f"{side_m:.3f} m",
        (cx_s - 40, cy_s + 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2
    )

    return ("square", x_r, y_r, side_m)
