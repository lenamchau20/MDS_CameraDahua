clc; clear; close all;

%% ================= CONFIG =================
filename = 'logs_jck/obs_2.csv';

const_y = 0.110;
offset  = 0.02;

% Vẽ đúng kích thước ellipsoids từ log detect
safety_margin_plot = 0.0; 
step_render = 5;

%% ================= STYLE CONFIG (CHUẨN BÁO CÁO) =================
FONT_NAME  = 'Times New Roman';
FONT_SIZE  = 11;
TITLE_SIZE = 12;
LINE_WD    = 2.0;

% Bảng màu Academic
color_main   = [0.00, 0.45, 0.74]; % Blue
color_target = [0.47, 0.67, 0.19]; % Green
color_ref    = [0.85, 0.33, 0.10]; % Red/Orange
color_dark   = [0.15, 0.15, 0.15];

colors_xyz  = [0.85, 0.16, 0.00;  % X - Red
               0.13, 0.55, 0.13;  % Y - Green
               0.00, 0.44, 0.74]; % Z - Blue

colors_joints = lines(6); % 6 màu phân biệt cho 6 khớp

%% ================= AUTO CREATE PATHS =================
[folder,~,~] = fileparts(filename);

% Đường dẫn lưu Video
videoFolder = fullfile(folder, 'video1obs');
if ~exist(videoFolder, 'dir'), mkdir(videoFolder); end

baseName = 'robot_motion_report';
i_video = 1;
while true
    video_path = fullfile(videoFolder, sprintf('%s_%d.mp4', baseName, i_video));
    if ~exist(video_path, 'file'), break; end
    i_video = i_video + 1;
end

% Đường dẫn lưu Ảnh (Figures)
imgFolder = fullfile(folder, 'figures_report');
if ~exist(imgFolder, 'dir'), mkdir(imgFolder); end

%% ================= LOAD DATA =================
data = readtable(filename);

x = data.actual_TCP_pose_0;
y = data.actual_TCP_pose_1;
z = data.actual_TCP_pose_2;

x_1 = data.joint_1_x; y_1 = data.joint_1_y; z_1 = data.joint_1_z;
x_2 = data.joint_2_x; y_2 = data.joint_2_y; z_2 = data.joint_2_z;
x_3 = data.joint_3_x; y_3 = data.joint_3_y; z_3 = data.joint_3_z;
x_4 = data.joint_4_x; y_4 = data.joint_4_y; z_4 = data.joint_4_z;
x_5 = data.joint_5_x; y_5 = data.joint_5_y; z_5 = data.joint_5_z;
x_6 = data.joint_6_x; y_6 = data.joint_6_y; z_6 = data.joint_6_z;

t = data.timestamp - data.timestamp(1);

vx = data.actual_TCP_speed_0;
vy = data.actual_TCP_speed_1;
vz = data.actual_TCP_speed_2;
v_norm = sqrt(vx.^2 + vy.^2 + vz.^2);

tx = data.target_x;
tz = data.target_z + offset;
ty = ones(size(tx))*const_y;

err_x = x - tx; err_y = y - ty; err_z = z - tz;

dist_1 = data.dist_joint1; dist_2 = data.dist_joint2; dist_3 = data.dist_joint3;
dist_4 = data.dist_joint4; dist_5 = data.dist_joint5; dist_6 = data.dist_joint6;
R1 = data.R1; R2 = data.R2;

theta_deg = rad2deg([data.theta1, data.theta2, data.theta3, data.theta4, data.theta5, data.theta6]);
t_min_deg = rad2deg([data.theta_min1, data.theta_min2, data.theta_min3, data.theta_min4, data.theta_min5, data.theta_min6]);
t_max_deg = rad2deg([data.theta_max1, data.theta_max2, data.theta_max3, data.theta_max4, data.theta_max5, data.theta_max6]);

ox1 = data.obs1_x; oz1 = data.obs1_z; oy1 = ones(size(ox1))*const_y;
a1 = data.obs1_a + safety_margin_plot; b1 = data.obs1_b + safety_margin_plot;   

ox2 = data.obs2_x; oz2 = data.obs2_z; oy2 = ones(size(ox2))*const_y;
a2 = data.obs2_a + safety_margin_plot; b2 = data.obs2_b + safety_margin_plot;   

theta = linspace(0,2*pi,100);
[u,v] = meshgrid(linspace(0,2*pi,30), linspace(0,pi,30));

%% ================= HELPER FUNCTION FOR SCIENTIFIC STYLE =================
apply_academic_style = @(ax, title_str, x_str, y_str) ...
    set(ax, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE, ...
            'XColor', color_dark, 'YColor', color_dark, ...
            'Box', 'on', 'LineWidth', 1.0, ...
            'XGrid', 'on', 'YGrid', 'on', 'GridLineStyle', ':', 'GridAlpha', 0.5) ...
    + title(ax, title_str, 'FontName', FONT_NAME, 'FontSize', TITLE_SIZE, 'FontWeight', 'bold', 'Color', color_dark) ...
    + xlabel(ax, x_str, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE) ...
    + ylabel(ax, y_str, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);

%% ================= FIGURE 1 : XY =================
fig1 = figure('Color','w'); ax1 = axes; hold on;
h_xy = plot(NaN,NaN,'LineWidth',LINE_WD,'Color',color_main);
h_xy_pt = plot(NaN,NaN,'o','MarkerFaceColor',color_ref,'MarkerEdgeColor','none','MarkerSize',6);
plot(x(1),y(1),'ko','MarkerFaceColor',color_dark,'MarkerSize',5);
h_target_xy = plot(NaN,NaN,'p','MarkerEdgeColor',color_target,'MarkerFaceColor',color_target,'MarkerSize',10);
h_obs1_xy = fill(NaN,NaN,[0.6 0.6 0.6],'FaceAlpha',0.4,'EdgeColor',[0.3 0.3 0.3]);
h_obs2_xy = fill(NaN,NaN,[0.2 0.6 0.9],'FaceAlpha',0.4,'EdgeColor',[0.1 0.4 0.7]);
apply_academic_style(ax1, 'Trajectory in XY-Plane', 'X Position (m)', 'Y Position (m)');
axis equal; axis([-0.6 0.1 -0.1 0.4]);

%% ================= FIGURE 2 : XZ =================
fig2 = figure('Color','w'); ax2 = axes; hold on;
h_xz = plot(NaN,NaN,'LineWidth',LINE_WD,'Color',color_main);
h_xz_pt = plot(NaN,NaN,'o','MarkerFaceColor',color_ref,'MarkerEdgeColor','none','MarkerSize',6);
plot(x(1),z(1),'ko','MarkerFaceColor',color_dark,'MarkerSize',5);
h_target_xz = plot(NaN,NaN,'p','MarkerEdgeColor',color_target,'MarkerFaceColor',color_target,'MarkerSize',10);
h_obs1_xz = fill(NaN,NaN,[0.6 0.6 0.6],'FaceAlpha',0.4,'EdgeColor',[0.3 0.3 0.3]);
h_obs2_xz = fill(NaN,NaN,[0.2 0.6 0.9],'FaceAlpha',0.4,'EdgeColor',[0.1 0.4 0.7]);
apply_academic_style(ax2, 'Trajectory in XZ-Plane', 'X Position (m)', 'Z Position (m)');
axis equal; axis([-0.6 0.1 0.05 0.5]);

%% ================= FIGURE 3 : 3D =================
fig3 = figure('Color','w'); ax3 = axes; hold on;
h_3d = plot3(NaN,NaN,NaN,'LineWidth',LINE_WD,'Color',color_main);
h_3d_pt = plot3(NaN,NaN,NaN,'o','MarkerFaceColor',color_ref,'MarkerEdgeColor','none','MarkerSize',6);
plot3(x(1),y(1),z(1),'ko','MarkerFaceColor',color_dark,'MarkerSize',5);
h_target_3d = plot3(NaN,NaN,NaN,'p','MarkerEdgeColor',color_target,'MarkerFaceColor',color_target,'MarkerSize',12);
h_obs1_3d = surf(nan(30),nan(30),nan(30),'FaceAlpha',0.25,'EdgeColor','none');
h_obs2_3d = surf(nan(30),nan(30),nan(30),'FaceAlpha',0.25,'EdgeColor','none');
apply_academic_style(ax3, '3D Spatial Trajectory', 'X (m)', 'Y (m)'); zlabel('Z (m)');
grid on; axis equal; view(3); axis([-0.6 0.1 -0.1 0.4 0.05 0.5]);

%% ================= FIGURE 4 : VELOCITY =================
fig4 = figure('Color','w'); 
ax4_1 = subplot(2,1,1); hold on;
h_v = plot(NaN,NaN,'LineWidth',LINE_WD,'Color',color_dark);
apply_academic_style(ax4_1, 'TCP Velocity Norm', 'Time (s)', '|V| (m/s)');

ax4_2 = subplot(2,1,2); hold on;
h_vx = plot(NaN,NaN,'Color',colors_xyz(1,:),'LineWidth',1.5);
h_vy = plot(NaN,NaN,'Color',colors_xyz(2,:),'LineWidth',1.5);
h_vz = plot(NaN,NaN,'Color',colors_xyz(3,:),'LineWidth',1.5);
apply_academic_style(ax4_2, 'Velocity Components', 'Time (s)', 'Velocity (m/s)');
lgd4 = legend('v_x', 'v_y', 'v_z', 'Orientation', 'horizontal', 'Location', 'northeast');
set(lgd4, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE-1);

%% ================= FIGURE 5 : JOINT TRAJECTORY =================
fig5 = figure('Color','w'); ax5 = axes; hold on;
h_j1 = plot3(NaN,NaN,NaN,'Color',colors_joints(1,:),'LineWidth',1.5);
h_j2 = plot3(NaN,NaN,NaN,'Color',colors_joints(2,:),'LineWidth',1.5);
h_j3 = plot3(NaN,NaN,NaN,'Color',colors_joints(3,:),'LineWidth',1.5);
h_j4 = plot3(NaN,NaN,NaN,'Color',colors_joints(4,:),'LineWidth',1.5);
h_j5 = plot3(NaN,NaN,NaN,'Color',colors_joints(5,:),'LineWidth',1.5);
h_j6 = plot3(NaN,NaN,NaN,'Color',colors_joints(6,:),'LineWidth',1.5);
apply_academic_style(ax5, 'Joint Cartesian Trajectories', 'X (m)', 'Y (m)'); zlabel('Z (m)');
grid on; axis equal; view(3); axis([-0.6 0.1 -0.1 0.4 0.05 0.5]);
lgd5 = legend('Link 1','Link 2','Link 3','Link 4','Link 5','Link 6','Location','northeast');
set(lgd5, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE-2);

%% ================= FIGURE 6 : TCP ERROR XYZ =================
fig6 = figure('Color','w'); ax6 = axes; hold on;
h_err_x = plot(NaN,NaN,'Color',colors_xyz(1,:),'LineWidth',LINE_WD);
h_err_y = plot(NaN,NaN,'Color',colors_xyz(2,:),'LineWidth',LINE_WD);
h_err_z = plot(NaN,NaN,'Color',colors_xyz(3,:),'LineWidth',LINE_WD);
apply_academic_style(ax6, 'TCP Position Deviation Tracking', 'Time (s)', 'Error (m)');
lgd6 = legend('e_x', 'e_y', 'e_z'); set(lgd6, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE);

%% ================= FIGURE 7 : DISTANCE JOINT =================
fig7 = figure('Color','w'); ax7 = axes; hold on;
h_d1 = plot(NaN,NaN,'Color',colors_joints(1,:),'LineWidth',1.2);
h_d2 = plot(NaN,NaN,'Color',colors_joints(2,:),'LineWidth',1.2);
h_d3 = plot(NaN,NaN,'Color',colors_joints(3,:),'LineWidth',1.2);
h_d4 = plot(NaN,NaN,'Color',colors_joints(4,:),'LineWidth',1.2);
h_d5 = plot(NaN,NaN,'Color',colors_joints(5,:),'LineWidth',1.2);
h_d6 = plot(NaN,NaN,'Color',colors_joints(6,:),'LineWidth',1.2);
h_R1 = plot(NaN,NaN,'k-.','LineWidth',2.0);
h_R2 = plot(NaN,NaN,'r:','LineWidth',2.0);
apply_academic_style(ax7, 'Minimum Distance from Joints to Obstacles', 'Time (s)', 'Distance (m)');
lgd7 = legend('d_1','d_2','d_3','d_4','d_5','d_6','R_1 (Safe)','R_2 (Influence)','NumColumns',2,'Location','northeast');
set(lgd7, 'FontName', FONT_NAME, 'FontSize', FONT_SIZE-2);

%% ================= FIGURE 8 : JOINT LIMITS (6 SUBPLOTS) =================
fig8 = figure('Color','w','Name','Joint Kinematic Limit Envelopes');
h_th = zeros(6,1); h_thmin = zeros(6,1); h_thmax = zeros(6,1); ax_j = zeros(6,1);

for i_joint = 1:6
    ax_j(i_joint) = subplot(3, 2, i_joint); hold on;
    h_thmax(i_joint) = plot(NaN, NaN, '--', 'Color', [0.8 0 0], 'LineWidth', 1.2); 
    h_th(i_joint)    = plot(NaN, NaN, 'Color', color_main, 'LineWidth', 1.8);     
    h_thmin(i_joint) = plot(NaN, NaN, '--', 'Color', [0.8 0 0], 'LineWidth', 1.2); 
    
    apply_academic_style(ax_j(i_joint), ['Joint \theta_' num2str(i_joint) ' Boundary'], 'Time (s)', 'Angle (deg)');
    ylim(ax_j(i_joint), [t_min_deg(1,i_joint)-15, t_max_deg(1,i_joint)+15]);
end

%% ================= VIDEO CONFIG =================
vout = VideoWriter(video_path,'MPEG-4');
vout.FrameRate = 30;
open(vout);

%% ================= MAIN LOOP =================
for i = 1:step_render:length(x)

    % Target update
    set(h_target_xy,'XData',tx(i),'YData',ty(i));
    set(h_target_xz,'XData',tx(i),'YData',tz(i));
    set(h_target_3d,'XData',tx(i),'YData',ty(i),'ZData',tz(i));
    
    % Links kinematic trajectory
    set(h_j1,'XData',x_1(1:i),'YData',y_1(1:i),'ZData',z_1(1:i));
    set(h_j2,'XData',x_2(1:i),'YData',y_2(1:i),'ZData',z_2(1:i));
    set(h_j3,'XData',x_3(1:i),'YData',y_3(1:i),'ZData',z_3(1:i));
    set(h_j4,'XData',x_4(1:i),'YData',y_4(1:i),'ZData',z_4(1:i));
    set(h_j5,'XData',x_5(1:i),'YData',y_5(1:i),'ZData',z_5(1:i));
    set(h_j6,'XData',x_6(1:i),'YData',y_6(1:i),'ZData',z_6(1:i));
    
    % Tracking Error
    set(h_err_x,'XData',t(1:i),'YData',err_x(1:i));
    set(h_err_y,'XData',t(1:i),'YData',err_y(1:i));
    set(h_err_z,'XData',t(1:i),'YData',err_z(1:i));
    
    % Obstacle Clearance
    set(h_d1,'XData',t(1:i),'YData',dist_1(1:i));
    set(h_d2,'XData',t(1:i),'YData',dist_2(1:i));
    set(h_d3,'XData',t(1:i),'YData',dist_3(1:i));
    set(h_d4,'XData',t(1:i),'YData',dist_4(1:i));
    set(h_d5,'XData',t(1:i),'YData',dist_5(1:i));
    set(h_d6,'XData',t(1:i),'YData',dist_6(1:i));
    set(h_R1,'XData',t(1:i),'YData',R1(1:i));
    set(h_R2,'XData',t(1:i),'YData',R2(1:i));
    
    % 6-Joint Limits Monitor
    for i_joint = 1:6
        set(h_thmax(i_joint), 'XData', t(1:i), 'YData', t_max_deg(1:i, i_joint));
        set(h_th(i_joint),    'XData', t(1:i), 'YData', theta_deg(1:i, i_joint));
        set(h_thmin(i_joint), 'XData', t(1:i), 'YData', t_min_deg(1:i, i_joint));
        xlim(ax_j(i_joint), [0, max(t(i), 1e-3)]);
    end

    % Obstacle 1 Render
    if ox1(i) ~= 0 && a1(i) > 0 && b1(i) > 0
        set(h_obs1_xy,'XData',ox1(i)+a1(i)*cos(theta),'YData',oy1(i)+a1(i)*sin(theta));
        set(h_obs1_xz,'XData',ox1(i)+a1(i)*cos(theta),'YData',oz1(i)+b1(i)*sin(theta));
        set(h_obs1_3d,'XData',ox1(i)+a1(i)*cos(u).*sin(v),...
                      'YData',oy1(i)+a1(i)*sin(u).*sin(v),...
                      'ZData',oz1(i)+b1(i)*cos(v));
    else
        set(h_obs1_xy,'XData',NaN,'YData',NaN);
        set(h_obs1_xz,'XData',NaN,'YData',NaN);
        set(h_obs1_3d,'XData',nan(30),'YData',nan(30),'ZData',nan(30));
    end

    % Obstacle 2 Render
    if ox2(i) ~= 0 && a2(i) > 0 && b2(i) > 0
        set(h_obs2_xy,'XData',ox2(i)+a2(i)*cos(theta),'YData',oy2(i)+a2(i)*sin(theta));
        set(h_obs2_xz,'XData',ox2(i)+a2(i)*cos(theta),'YData',oz2(i)+b2(i)*sin(theta));
        set(h_obs2_3d,'XData',ox2(i)+a2(i)*cos(u).*sin(v),...
                      'YData',oy2(i)+a2(i)*sin(u).*sin(v),...
                      'ZData',oz2(i)+b2(i)*cos(v));
    else
        set(h_obs2_xy,'XData',NaN,'YData',NaN);
        set(h_obs2_xz,'XData',NaN,'YData',NaN);
        set(h_obs2_3d,'XData',nan(30),'YData',nan(30),'ZData',nan(30));
    end

    % Robot TCP Core Paths
    set(h_xy,'XData',x(1:i),'YData',y(1:i)); set(h_xy_pt,'XData',x(i),'YData',y(i));
    set(h_xz,'XData',x(1:i),'YData',z(1:i)); set(h_xz_pt,'XData',x(i),'YData',z(i));
    set(h_3d,'XData',x(1:i),'YData',y(1:i),'ZData',z(1:i)); set(h_3d_pt,'XData',x(i),'YData',y(i),'ZData',z(i));

    % Velocities profile
    set(h_v,'XData',t(1:i),'YData',v_norm(1:i));
    set(h_vx,'XData',t(1:i),'YData',vx(1:i));
    set(h_vy,'XData',t(1:i),'YData',vy(1:i));
    set(h_vz,'XData',t(1:i),'YData',vz(1:i));

    drawnow;

    %% ===== CONVERT FRAME TO 4x2 INTERPOLATED MATRIX =====
    f1 = getframe(fig1); f2 = getframe(fig2); f3 = getframe(fig3); f4 = getframe(fig4);
    f5 = getframe(fig5); f6 = getframe(fig6); f7 = getframe(fig7); f8 = getframe(fig8);

    img1 = imresize(f1.cdata,[480 640]); img2 = imresize(f2.cdata,[480 640]);
    img3 = imresize(f3.cdata,[480 640]); img4 = imresize(f4.cdata,[480 640]);
    img5 = imresize(f5.cdata,[480 640]); img6 = imresize(f6.cdata,[480 640]);
    img7 = imresize(f7.cdata,[480 640]); img8 = imresize(f8.cdata,[480 640]);
    
    combined = [img1 img2;
                img3 img4;
                img5 img6;
                img7 img8];
                
    writeVideo(vout,combined);
end

close(vout);
disp(['Academic video rendered and saved: ', video_path]);

%% ================= SAVE HIGH-QUALITY FIGURES FOR REPORT =================
disp('Saving high-resolution figures for thesis report...');

% Thiết lập xuất ảnh dạng vector/hình nén chất lượng cao (300 DPI)
resolution_dpi = '-r300'; 

exportgraphics(fig1, fullfile(imgFolder, 'fig1_trajectory_xy.png'), 'Resolution', 300);
exportgraphics(fig2, fullfile(imgFolder, 'fig2_trajectory_xz.png'), 'Resolution', 300);
exportgraphics(fig3, fullfile(imgFolder, 'fig3_spatial_3d.png'), 'Resolution', 300);
exportgraphics(fig4, fullfile(imgFolder, 'fig4_tcp_velocity.png'), 'Resolution', 300);
exportgraphics(fig5, fullfile(imgFolder, 'fig5_joint_cartesian.png'), 'Resolution', 300);
exportgraphics(fig6, fullfile(imgFolder, 'fig6_tcp_error.png'), 'Resolution', 300);
exportgraphics(fig7, fullfile(imgFolder, 'fig7_obstacle_distance.png'), 'Resolution', 300);
exportgraphics(fig8, fullfile(imgFolder, 'fig8_joint_limits.png'), 'Resolution', 300);

disp(['All report figures are successfully saved in: ', imgFolder]);