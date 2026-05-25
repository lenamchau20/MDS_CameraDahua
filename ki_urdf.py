import roboticstoolbox as rtb
import numpy as np
import spatialmath as sm
import matplotlib.pyplot as plt

robot = rtb.models.DH.UR3()

def DH_transform(a, alpha, d, theta):
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    T = np.array([
        [ct, -st, 0, a],
        [st * ca, ct * ca, -sa, -d * sa],
        [st * sa, ct * sa, ca, d * ca],
        [0, 0, 0, 1]
    ])
    return T


def JointKinematics(q):
    """
    Forward Kinematics + Jacobian bằng Finite Difference (khớp thực tế nhất)
    """
    # ================== DH ĐÃ TUNE (bạn có thể tiếp tục chỉnh nhỏ) ==================
    # d1 = 0.1519 + 0.00137
    # d2 = 0.1198 - 0.00186
    # a3 = 0.24365 - 0.00080
    # a4 = 0.21325 - 0.00027
    # d3 = -0.0925 - 0.00312
    # d4 = 0.08535 + 0.00521
    # d5 = 0.08535 - 0.00087
    # d6 = 0.0819  + 0.00102
    d1 = 0.1519
    d2 = 0.1198
    a3 = 0.24365
    a4 = 0.21325
    d3 = -0.0925
    d4 = 0.08535
    d5 = 0.08535
    d6 = 0.0819

    # Forward Kinematics
    T01 = DH_transform(0,      0,      d1, q[0])
    T12 = DH_transform(0, np.pi/2,     d2, q[1] + np.pi)
    T23 = DH_transform(a3,     0,      d3, q[2])
    T34 = DH_transform(a4,     0,      d4, q[3] - np.pi)
    T45 = DH_transform(0, np.pi/2,     d5, q[4] + np.pi)
    T56 = DH_transform(0, np.pi/2,     d6, q[5] - np.pi)

    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34
    T05 = T04 @ T45
    T06 = T05 @ T56

    Ts = [np.eye(4), T01, T02, T03, T04, T05, T06]

    p = np.zeros((3, 6))
    z = np.zeros((3, 6))
    for i in range(6):
        p[:, i] = Ts[i+1][:3, 3]
        z[:, i] = Ts[i][:3, 2]

    Jp = np.zeros((3, 6, 6))    
    # Bước 1: Tính toán toàn bộ các ma trận vị trí từng khớp
    for i in range(6):
        Ji = robot.jacob0(q, end=robot.links[i])
        Jp[:, :, i] = Ji[:3, :]
        
    return p, Jp, T06, z

# # ==========================================
# # TEST VỚI CẤU HÌNH GÓC ĐỂ ROBOT ĐỨNG THẲNG
# # ==========================================
# # Thử nghiệm cấu hình q của bạn hoặc cấu hình Home chuẩn
# q_deg = np.array([-179.40, -42.14, -132.36, -92.97, 89.72, 0])  # Cấu hình Home chuẩn (các khớp thẳng hàng)
# q = np.radians(q_deg)

# p, Jp, T06, z = JointKinematics(q)

# # Vẽ lại đồ thị kiểm tra dạng hình học
# fig = plt.figure()
# ax = fig.add_subplot(111, projection='3d')
# ax.scatter(0, 0, 0, color='k', s=100, label='Base')

# # Nối các điểm từ Base (0,0,0) qua các khớp p
# x_plot = np.insert(p[0, :], 0, 0)
# y_plot = np.insert(p[1, :], 0, 0)
# z_plot = np.insert(p[2, :], 0, 0)
# ax.plot(x_plot, y_plot, z_plot, '-o', linewidth=3, color='crimson')

# for i in range(6):
#     ax.text(p[0, i], p[1, i], p[2, i], f'L{i+1}', fontsize=12, fontweight='bold')
#     print(f"Link {i+1} position: ({p[0, i]:.4f}, {p[1, i]:.4f}, {p[2, i]:.4f})")
# ax.set_xlabel('X')
# ax.set_ylabel('Y')
# ax.set_zlabel('Z')
# ax.set_title('Robot Link Positions')

# plt.show()