import time
from rtde_receive import RTDEReceiveInterface

rtde_r = RTDEReceiveInterface("169.254.200.99")
samples = 100
times = []

for i in range(samples):
    t_start = time.perf_counter()
    # Lấy thời gian timestamp từ chính gói tin của Robot
    robot_timestamp = rtde_r.getTimestamp() 
    times.append(robot_timestamp)
    # Đợi gói tin tiếp theo
    time.sleep(0.001) 

# Tính khoảng cách giữa các timestamp liên tiếp
diffs = [times[i] - times[i-1] for i in range(1, len(times))]
avg_diff = sum(diffs) / len(diffs)
print(f"Chu kỳ trung bình: {avg_diff:.6f} s")
print(f"Tần số tương ứng: {1/avg_diff:.2f} Hz")