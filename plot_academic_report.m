%% =======================================================================
%  ĐỒ ÁN TỐT NGHIỆP: TỐI ƯU HÓA THUẬT TOÁN NÉ VẬT CẢN ROBOT UR3 TIME-REAL
%  File: plot_academic_report.m (Mã nguồn Vẽ đồ thị chuẩn Academic IEEE)
%  Mục đích: Đọc dữ liệu thực nghiệm .csv từ Python, phân tích số liệu khoa học
%% =======================================================================

clclc; clear; close all;

%% ==================== CẤU HÌNH ĐƯỜNG DẪN DỮ LIỆU ====================
filename = 'logs_jck/obs_2.csv'; % Đường dẫn tới file log thực nghiệm vừa chạy
imgFolder = 'report_outputs';
if ~exist(imgFolder, 'dir')
    mkdir(imgFolder);
end

%% ==================== ĐỊNH DẠNG HỌC THUẬT (IEEE STYLE) ====================
FONT_NAME  = 'Times New Roman';
FONT_SIZE  = 11;
TITLE_SIZE = 12;
LINE_WD    = 1.8;

% Bảng màu chuyên dụng cho bài báo khoa học (RGB Normalized)
color_robot  = [0.00, 0.45, 0.74]; % Blue - Robot TCP
color_target = [0.47, 0.67, 0.19]; % Green - Mục tiêu Đích
color_obs1   = [0.85, 0.33, 0.10]; % Red/Orange - Vật cản 1
color_obs2   = [0.93, 0.69, 0.13]; % Yellow/Amber - Vật cản 2
color_bound  = [0.64, 0.08, 0.18]; % Dark Red - Biên nguy hiểm

%% ==================== ĐỌC VÀ TIỀN XỬ LÝ DỮ LIỆU LOG ====================
disp('[Hệ thống] Đang đọc tệp tin dữ liệu log thực nghiệm CSV...');
opts = detectImportOptions(filename);
opts.VariableNamingRule = 'preserve';
data = readtable(filename, opts);

% Tách các trường dữ liệu dựa theo cấu trúc tiêu đề đồng bộ từ Python
t = data.timestamp;
dt_real = diff(t); % Tính chu kỳ trích xuất thực tế nhằm đánh giá Jitter

% Tọa độ TCP thực tế của Robot (x, y, z)
tcp_x = data.actual_TCP_pose_0;
tcp_y = data.actual_TCP_pose_1;
tcp_z = data.actual_TCP_pose_2;

% Vận tốc TCP thực tế (v_x, v_y, v_z)
v_x = data.actual_TCP_speed_0;
v_y = data.actual_TCP_speed_1;
v_z = data.actual_TCP_speed_2;

% Khoảng cách an toàn từ 6 khớp đến vật cản
dist_j = [data.dist_joint1, data.dist_joint2, data.dist_joint3, ...
          data.dist_joint4, data.dist_joint5, data.dist_joint6];
R1 = data.R1; % Bán kính cốt lõi nguy hiểm
R2 = data.R2; % Biên an toàn bắt đầu kích hoạt lực đẩy né vật cản

% Trạng thái góc khớp thực tế và biên giới hạn hàm thế ảo
q = [data.theta1, data.theta2, data.theta3, data.theta4, data.theta5, data.theta6];
q_min = [data.theta_min1, data.theta_min2, data.theta_min3, data.theta_min4, data.theta_min5, data.theta_min6];
q_max = [data.theta_max1, data.theta_max2, data.theta_max3, data.theta_max4, data.theta_max5, data.theta_max6];

% Đích đến (Target) di động
tar_x = data.target_x;
tar_z = data.target_z;

% Thuộc tính hình học động của các vật cản (Tọa độ tâm và độ dài bán trục Elip)
obs1_x = data.obs1_x; obs1_z = data.obs1_z; obs1_a = data.obs1_a; obs1_b = data.obs1_b;
obs2_x = data.obs2_x; obs2_z = data.obs2_z; obs2_a = data.obs2_a; obs2_b = data.obs2_b;

N = length(t);
disp(['[Hệ thống] Tải thành công ', num2str(N), ' mẫu dữ liệu chu kỳ thời gian thực.']);

%% =======================================================================
%  HÌNH 1: QUỸ ĐẠO KHÔNG GIAN 2D (X-Z) - ĐIỀU KHIỂN BÁM ĐÍCH VÀ NÉ VẬT CẢN
%  =======================================================================
fig1 = figure('Color', 'w', 'Position', [100, 100, 600, 480]);
hold on; grid on; box on;

% Vẽ biên dạng hình học của các vật cản động tại thời điểm giữa hành trình thực nghiệm
mid_idx = round(N / 2);

% Vật cản động số 1 (Vẽ Elip thực tế + Vùng ảnh hưởng an toàn R2)
if obs1_a(mid_idx) > 0
    phi = linspace(0, 2*pi, 100);
    % Vùng lõi vật cản cơ lý
    cx1 = obs1_x(mid_idx) + obs1_a(mid_idx)*cos(phi);
    cz1 = obs1_z(mid_idx) + obs1_b(mid_idx)*sin(phi);
    fill(cx1, cz1, color_obs1, 'FaceAlpha', 0.3, 'EdgeColor', color_obs1, 'LineWidth', 1.2);
    % Biên an toàn mở rộng kích hoạt thuật toán đẩy
    cx1_safe = obs1_x(mid_idx) + (obs1_a(mid_idx) + R2(mid_idx))*cos(phi);
    cz1_safe = obs1_z(mid_idx) + (obs1_b(mid_idx) + R2(mid_idx))*sin(phi);
    plot(cx1_safe, cz1_safe, '--', 'Color', color_obs1, 'LineWidth', 1.0);
end

% Vật cản động số 2
if obs2_a(mid_idx) > 0
    cx2 = obs2_x(mid_idx) + obs2_a(mid_idx)*cos(phi);
    cz2 = obs2_z(mid_idx) + obs2_b(mid_idx)*sin(phi);
    fill(cx2, cz2, color_obs2, 'FaceAlpha', 0.3, 'EdgeColor', color_obs2, 'LineWidth', 1.2);
    
    cx2_safe = obs2_x(mid_idx) + (obs2_a(mid_idx) + R2(mid_idx))*cos(phi);
    cz2_safe = obs2_z(mid_idx) + (obs2_b(mid_idx) + R2(mid_idx))*sin(phi);
    plot(cx2_safe, cz2_safe, '--', 'Color', color_obs2, 'LineWidth', 1.0);
end

% Quỹ đạo di chuyển của Target di động và TCP Robot
plot(tar_x, tar_z, '-.', 'Color', color_target, 'LineWidth', LINE_WD);
plot(tcp_x, tcp_z, 'Color', color_robot, 'LineWidth', LINE_WD + 0.5);

% Điểm bắt đầu và kết thúc hành trình
plot(tcp_x(1), tcp_z(1), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6);
plot(tcp_x(end), tcp_z(end), 'ks', 'MarkerFaceColor', 'g', 'MarkerSize', 6);

xlabel('Tọa độ trục X (m)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylabel('Tọa độ trục Z (m)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
title('Quỹ đạo chuyển động của Robot trong mặt phẳng Cartesian X-Z', 'FontName', FONT_NAME, 'FontSize', TITLE_SIZE, 'FontWeight', 'bold');
legend({'Vật cản động 1', 'Biên ảnh hưởng 1', 'Vật cản động 2', 'Biên ảnh hưởng 2', 'Quỹ đạo Mục tiêu', 'Quỹ đạo thực tế TCP', 'Điểm xuất phát', 'Đích đến'}, ...
       'FontName', FONT_NAME, 'FontSize', FONT_SIZE - 2, 'Location', 'Best');
set(gca, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
axis equal;

%% =======================================================================
%  HÌNH 2: KHOẢNG CÁCH TỪ CÁC KHỚP ROBOT TỚI VẬT CẢN THEO THỜI GIAN
%  =======================================================================
fig2 = figure('Color', 'w', 'Position', [150, 150, 600, 400]);
hold on; grid on; box on;

% Tìm khoảng cách ngắn nhất trong 6 khớp tại mỗi thời điểm để vẽ đường bao tối thiểu
min_dist_to_obs = min(dist_j, [], 2);

plot(t, min_dist_to_obs, 'Color', color_robot, 'LineWidth', LINE_WD);
% Vẽ các ngưỡng an toàn động lý thuyết R1 và R2
plot(t, R1, 'r--', 'LineWidth', 1.2);
plot(t, R2, 'm--', 'LineWidth', 1.2);

xlabel('Thời gian thực nghiệm t (s)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylabel('Khoảng cách ngắn nhất d_{min} (m)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
title('Khoảng cách tiệm cận từ cấu trúc Robot tới chướng ngại vật', 'FontName', FONT_NAME, 'FontSize', TITLE_SIZE, 'FontWeight', 'bold');
legend({'Khoảng cách thực tế d_{min}', 'Biên nguy hiểm cốt lõi (R_1)', 'Biên kích hoạt thuật toán né (R_2)'}, ...
       'FontName', FONT_NAME, 'FontSize', FONT_SIZE - 1, 'Location', 'Best');
set(gca, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylim([0, max(min_dist_to_obs)*1.2]);

%% =======================================================================
%  HÌNH 3: TRẠNG THÁI GÓC KHỚP VÀ BIÊN GIỚI HẠN HÀM THẾ ẢO (MÔ TẢ KHỚP 1)
%  =======================================================================
fig3 = figure('Color', 'w', 'Position', [200, 200, 600, 400]);
hold on; grid on; box on;

% Minh họa khớp số 1 (Khớp chịu ảnh hưởng lớn nhất khi xoay né vật cản cơ sở)
plot(t, q(:, 1), 'Color', color_robot, 'LineWidth', LINE_WD);
plot(t, q_min(:, 1), 'r--', 'LineWidth', 1.2);
plot(t, q_max(:, 1), 'r--', 'LineWidth', 1.2);

xlabel('Thời gian t (s)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylabel('Góc quay khớp \theta_1 (rad)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
title('Trạng thái không gian góc khớp thực tế và Biên giới hạn hàm thế ảo', 'FontName', FONT_NAME, 'FontSize', TITLE_SIZE, 'FontWeight', 'bold');
legend({'Góc khớp thực tế \theta_1', 'Giới hạn động ảo \theta_{min} / \theta_{max}'}, ...
       'FontName', FONT_NAME, 'FontSize', FONT_SIZE - 1, 'Location', 'Best');
set(gca, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);

%% =======================================================================
%  HÌNH 4: PHÂN TÍCH CHU KỲ THỜI GIAN THỰC (SAMPLING TIME) VÀ SAI SỐ JITTER
%  =======================================================================
fig4 = figure('Color', 'w', 'Position', [250, 250, 600, 400]);
hold on; grid on; box on;

t_mid = t(1:end-1) + dt_real/2;
% Đổi chu kỳ sang đơn vị mili-giây (ms)
plot(t_mid, dt_real * 1000, 'Color', [0.13, 0.55, 0.13], 'LineWidth', 1.2);

% Đường thẳng danh định mục tiêu 20ms (50Hz)
line([t(1), t(end)], [20, 20], 'Color', 'r', 'LineWidth', 1.5, 'LineStyle', '--');

xlabel('Thời gian thực nghiệm t (s)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylabel('Chu kỳ lấy mẫu thực tế \Delta t (ms)', 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
title('Đánh giá độ ổn định chu kỳ thời gian thực (Real-time Jitter)', 'FontName', FONT_NAME, 'FontSize', TITLE_SIZE, 'FontWeight', 'bold');
legend({'Chu kỳ thực tế thu được', 'Chu kỳ vàng danh định 20 ms (50 Hz)'}, ...
       'FontName', FONT_NAME, 'FontSize', FONT_SIZE - 1, 'Location', 'Best');
set(gca, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);
ylim([10, 30]); % Giới hạn zoom sát dải sai số 20ms để hội đồng thấy rõ Jitter nhỏ

%% ==================== XUẤT ĐỒ THỊ CHẤT LƯỢNG CAO (300 DPI) ====================
disp('[Hệ thống] Đang xuất toàn bộ đồ thị chất lượng cao (300 DPI) ra thư mục...');
exportgraphics(fig1, fullfile(imgFolder, 'fig1_trajectory_xz.png'), 'Resolution', 300);
exportgraphics(fig2, fullfile(imgFolder, 'fig2_minimum_distance.png'), 'Resolution', 300);
exportgraphics(fig3, fullfile(imgFolder, 'fig3_joint_space_virtual.png'), 'Resolution', 300);
exportgraphics(fig4, fullfile(imgFolder, 'fig4_realtime_jitter.png'), 'Resolution', 300);
disp('[Hệ thống] Hoàn tất! Toàn bộ 4 tệp ảnh .png độ phân giải cao đã sẵn sàng để đưa vào đồ án.');