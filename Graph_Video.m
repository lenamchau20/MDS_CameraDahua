clc; clear; close all;

%% ================= CONFIG =================
filename = 'logs_jck/obs_2.csv';

const_y = 0.110;
offset  = 0.02;

% Lấy trực tiếp bán trục ellipsoid từ log:
% obs1_a, obs1_b, obs2_a, obs2_b
%
% Nếu muốn vẽ đúng kích thước detect: để 0
% Nếu muốn vẽ vùng đã cộng safety margin giống lúc tránh vật cản: đặt 0.03
safety_margin_plot = 0.0;

step_render = 5;

colors = lines(1);

%% ================= AUTO CREATE VIDEO PATH =================
% lấy folder hiện tại của file csv
[folder,~,~] = fileparts(filename);

% tạo folder video
videoFolder = fullfile(folder, 'video1obs');
if ~exist(videoFolder, 'dir')
    mkdir(videoFolder);
end

% auto đặt tên không trùng
baseName = 'robot_motion';
i_video = 1;

while true
    video_path = fullfile(videoFolder, sprintf('%s_%d.mp4', baseName, i_video));

    if ~exist(video_path, 'file')
        break;
    end

    i_video = i_video + 1;
end

%% ================= LOAD DATA =================
data = readtable(filename);

% ===== Robot pose =====
x = data.actual_TCP_pose_0;
y = data.actual_TCP_pose_1;
z = data.actual_TCP_pose_2;
% ===== Robot joints =====
x_1 = data.joint_1_x; y_1 = data.joint_1_y; z_1 = data.joint_1_z;
x_2 = data.joint_2_x; y_2 = data.joint_2_y; z_2 = data.joint_2_z;
x_3 = data.joint_3_x; y_3 = data.joint_3_y; z_3 = data.joint_3_z;
x_4 = data.joint_4_x; y_4 = data.joint_4_y; z_4 = data.joint_4_z;
x_5 = data.joint_5_x; y_5 = data.joint_5_y; z_5 = data.joint_5_z;
x_6 = data.joint_6_x; y_6 = data.joint_6_y; z_6 = data.joint_6_z;
% ===== Time =====
t = data.timestamp - data.timestamp(1);

% ===== Velocity =====
vx = data.actual_TCP_speed_0;
vy = data.actual_TCP_speed_1;
vz = data.actual_TCP_speed_2;
v_norm = sqrt(vx.^2 + vy.^2 + vz.^2);

% ===== Target =====
tx = data.target_x;
tz = data.target_z + offset;
ty = ones(size(tx))*const_y;
% ===== TCP POSITION ERROR =====
err_x = x - tx;
err_y = y - ty;
err_z = z - tz;
tcp_error = sqrt(err_x.^2 + err_y.^2 + err_z.^2);
%=============distance_joint=========
dist_1=data.dist_joint1;
dist_2=data.dist_joint2;
dist_3=data.dist_joint3;
dist_4=data.dist_joint4;
dist_5=data.dist_joint5;
dist_6=data.dist_joint6;
R1=data.R1;
R2=data.R2;
% ===== Obstacle 1 =====
ox1 = data.obs1_x;
oz1 = data.obs1_z;
oy1 = ones(size(ox1))*const_y;

% Bán trục obstacle 1 lấy từ log
a1 = data.obs1_a + safety_margin_plot;   % bán trục theo X/Y
b1 = data.obs1_b + safety_margin_plot;   % bán trục theo Z

% ===== Obstacle 2 =====
ox2 = data.obs2_x;
oz2 = data.obs2_z;
oy2 = ones(size(ox2))*const_y;

% Bán trục obstacle 2 lấy từ log
a2 = data.obs2_a + safety_margin_plot;   % bán trục theo X/Y
b2 = data.obs2_b + safety_margin_plot;   % bán trục theo Z

theta = linspace(0,2*pi,100);
[u,v] = meshgrid(linspace(0,2*pi,30), linspace(0,pi,30));

%% ================= FIGURE 1 : XY =================
fig1 = figure('Color','w'); hold on;

h_xy = plot(NaN,NaN,'LineWidth',2,'Color',colors(1,:));
h_xy_pt = plot(NaN,NaN,'ro','MarkerFaceColor','r');
plot(x(1),y(1),'ko','MarkerFaceColor','k');

h_target_xy = plot(NaN,NaN,'g*','MarkerSize',10);

h_obs1_xy = fill(NaN,NaN,[0.7 0.7 0.7], ...
    'FaceAlpha',0.45,'EdgeColor',[0.2 0.2 0.2]);

h_obs2_xy = fill(NaN,NaN,[0.2 0.6 1], ...
    'FaceAlpha',0.45,'EdgeColor',[0 0 1]);

xlabel('X'); ylabel('Y');
title('XY View');
axis equal; grid on;
axis([-0.6 0.1 -0.1 0.4]);

%% ================= FIGURE 2 : XZ =================
fig2 = figure('Color','w'); hold on;

h_xz = plot(NaN,NaN,'LineWidth',2,'Color',colors(1,:));
h_xz_pt = plot(NaN,NaN,'ro','MarkerFaceColor','r');
plot(x(1),z(1),'ko','MarkerFaceColor','k');

h_target_xz = plot(NaN,NaN,'g*','MarkerSize',10);

h_obs1_xz = fill(NaN,NaN,[0.7 0.7 0.7], ...
    'FaceAlpha',0.6,'EdgeColor',[0.2 0.2 0.2]);

h_obs2_xz = fill(NaN,NaN,[0.2 0.6 1], ...
    'FaceAlpha',0.6,'EdgeColor',[0 0 1]);

xlabel('X'); ylabel('Z');
title('XZ View');
axis equal; grid on;
axis([-0.6 0.1 0.05 0.5]);

%% ================= FIGURE 3 : 3D =================
fig3 = figure('Color','w'); hold on;

h_3d = plot3(NaN,NaN,NaN,'LineWidth',2,'Color',colors(1,:));
h_3d_pt = plot3(NaN,NaN,NaN,'ro','MarkerFaceColor','r');
plot3(x(1),y(1),z(1),'ko','MarkerFaceColor','k');

h_target_3d = plot3(NaN,NaN,NaN,'g*','MarkerSize',10);

h_obs1_3d = surf(nan(30),nan(30),nan(30), ...
    'FaceAlpha',0.35,'EdgeColor','none');

h_obs2_3d = surf(nan(30),nan(30),nan(30), ...
    'FaceAlpha',0.35,'EdgeColor','none');

xlabel('X'); ylabel('Y'); zlabel('Z');
title('3D View');
grid on; axis equal;
view(3);
axis([-0.6 0.1 -0.1 0.4 0.05 0.5]);

%% ================= FIGURE 4 : VELOCITY =================
fig4 = figure('Color','w');

subplot(2,1,1); hold on;
h_v = plot(NaN,NaN,'LineWidth',2);
xlabel('Time (s)');
ylabel('|V|');
title('Velocity Norm');
grid on;

subplot(2,1,2); hold on;
h_vx = plot(NaN,NaN,'r');
h_vy = plot(NaN,NaN,'g');
h_vz = plot(NaN,NaN,'b');

xlabel('Time (s)');
ylabel('Velocity');
title('Velocity Components');
legend('Vx','Vy','Vz');
grid on;
%% ================= FIGURE 5 : JOINT TRAJECTORY =================
fig5 = figure('Color','w'); hold on;

h_j1 = plot3(NaN,NaN,NaN,'r','LineWidth',2);
h_j2 = plot3(NaN,NaN,NaN,'g','LineWidth',2);
h_j3 = plot3(NaN,NaN,NaN,'b','LineWidth',2);
h_j4 = plot3(NaN,NaN,NaN,'c','LineWidth',2);
h_j5 = plot3(NaN,NaN,NaN,'m','LineWidth',2);
h_j6 = plot3(NaN,NaN,NaN,'k','LineWidth',2);
h_obs1_xz = fill(NaN,NaN,[0.7 0.7 0.7], ...
    'FaceAlpha',0.6,'EdgeColor',[0.2 0.2 0.2]);

h_obs2_xz = fill(NaN,NaN,[0.2 0.6 1], ...
    'FaceAlpha',0.6,'EdgeColor',[0 0 1]);

xlabel('X');
ylabel('Y');
zlabel('Z');

title('Joint Trajectories');
grid on;
axis equal;
view(3);

legend('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6');

axis([-0.6 0.1 -0.1 0.4 0.05 0.5]);
%% ================= FIGURE 6 : TCP ERROR XYZ =================
fig6 = figure('Color','w'); hold on;

h_err_x = plot(NaN,NaN,'r','LineWidth',2);
h_err_y = plot(NaN,NaN,'g','LineWidth',2);
h_err_z = plot(NaN,NaN,'b','LineWidth',2);

xlabel('Time (s)');
ylabel('Position Error (m)');
title('TCP Position Error');

legend('Error X','Error Y','Error Z');

grid on;
%% =====================FIGURE 7 : DISTANCE JOINT R1,R2=========
fig7 = figure('Color','w');hold on;
h_d1 = plot(NaN,NaN,'r','LineWidth',2);
h_d2 = plot(NaN,NaN,'g','LineWidth',2);
h_d3 = plot(NaN,NaN,'b','LineWidth',2);
h_d4 = plot(NaN,NaN,'c','LineWidth',2);
h_d5 = plot(NaN,NaN,'m','LineWidth',2);
h_d6 = plot(NaN,NaN,'k','LineWidth',2);
h_R1 = plot(NaN,NaN,'k','LineWidth',2);
h_R2 = plot(NaN,NaN,'k','LineWidth',2);
xlabel('Time (s)');
ylabel('dist error (m)');
title('Distance of joint');

legend('dist_1','dist_2','dist_3','dist_4','dist_5','dist_6','R1','R2');
grid on;
%% ================= VIDEO =================
vout = VideoWriter(video_path,'MPEG-4');
vout.FrameRate = 30;
open(vout);

%% ================= MAIN LOOP =================
for i = 1:step_render:length(x)

    %% ===== TARGET =====
    set(h_target_xy,'XData',tx(i),'YData',ty(i));
    set(h_target_xz,'XData',tx(i),'YData',tz(i));
    set(h_target_3d,'XData',tx(i),'YData',ty(i),'ZData',tz(i));
    %% ===== JOINT TRAJECTORY =====
    set(h_j1,'XData',x_1(1:i),'YData',y_1(1:i),'ZData',z_1(1:i));
    set(h_j2,'XData',x_2(1:i),'YData',y_2(1:i),'ZData',z_2(1:i));
    set(h_j3,'XData',x_3(1:i),'YData',y_3(1:i),'ZData',z_3(1:i));
    set(h_j4,'XData',x_4(1:i),'YData',y_4(1:i),'ZData',z_4(1:i));
    set(h_j5,'XData',x_5(1:i),'YData',y_5(1:i),'ZData',z_5(1:i));
    set(h_j6,'XData',x_6(1:i),'YData',y_6(1:i),'ZData',z_6(1:i));
    %% ===== TCP ERROR XYZ =====
    set(h_err_x,'XData',t(1:i),'YData',err_x(1:i));
    set(h_err_y,'XData',t(1:i),'YData',err_y(1:i));
    set(h_err_z,'XData',t(1:i),'YData',err_z(1:i));
    %% ======== dist==========================
    set(h_d1,'XData',t(1:i),'YData',dist_1(1:i));
    set(h_d2,'XData',t(1:i),'YData',dist_2(1:i));
    set(h_d3,'XData',t(1:i),'YData',dist_3(1:i));
    set(h_d4,'XData',t(1:i),'YData',dist_4(1:i));
    set(h_d5,'XData',t(1:i),'YData',dist_5(1:i));
    set(h_d6,'XData',t(1:i),'YData',dist_6(1:i));
    set(h_R1,'XData',t(1:i),'YData',R1(1:i));
    set(h_R2,'XData',t(1:i),'YData',R2(1:i));
    %% ===== OBSTACLE 1 =====
    if ox1(i) ~= 0 && a1(i) > 0 && b1(i) > 0

        % XY view: ellipsoid có bán trục X = a, Y = a
        set(h_obs1_xy,...
            'XData',ox1(i)+a1(i)*cos(theta),...
            'YData',oy1(i)+a1(i)*sin(theta));

        % XZ view: ellipse có bán trục X = a, Z = b
        set(h_obs1_xz,...
            'XData',ox1(i)+a1(i)*cos(theta),...
            'YData',oz1(i)+b1(i)*sin(theta));

        % 3D: ellipsoid có bán trục X = a, Y = a, Z = b
        set(h_obs1_3d,...
            'XData',ox1(i)+a1(i)*cos(u).*sin(v),...
            'YData',oy1(i)+a1(i)*sin(u).*sin(v),...
            'ZData',oz1(i)+b1(i)*cos(v));
    else
        set(h_obs1_xy,'XData',NaN,'YData',NaN);
        set(h_obs1_xz,'XData',NaN,'YData',NaN);
        set(h_obs1_3d,'XData',nan(30),'YData',nan(30),'ZData',nan(30));
    end

    %% ===== OBSTACLE 2 =====
    if ox2(i) ~= 0 && a2(i) > 0 && b2(i) > 0

        % XY view: ellipsoid có bán trục X = a, Y = a
        set(h_obs2_xy,...
            'XData',ox2(i)+a2(i)*cos(theta),...
            'YData',oy2(i)+a2(i)*sin(theta));

        % XZ view: ellipse có bán trục X = a, Z = b
        set(h_obs2_xz,...
            'XData',ox2(i)+a2(i)*cos(theta),...
            'YData',oz2(i)+b2(i)*sin(theta));

        % 3D: ellipsoid có bán trục X = a, Y = a, Z = b
        set(h_obs2_3d,...
            'XData',ox2(i)+a2(i)*cos(u).*sin(v),...
            'YData',oy2(i)+a2(i)*sin(u).*sin(v),...
            'ZData',oz2(i)+b2(i)*cos(v));
    else
        set(h_obs2_xy,'XData',NaN,'YData',NaN);
        set(h_obs2_xz,'XData',NaN,'YData',NaN);
        set(h_obs2_3d,'XData',nan(30),'YData',nan(30),'ZData',nan(30));
    end

    %% ===== ROBOT PATH =====
    set(h_xy,'XData',x(1:i),'YData',y(1:i));
    set(h_xy_pt,'XData',x(i),'YData',y(i));

    set(h_xz,'XData',x(1:i),'YData',z(1:i));
    set(h_xz_pt,'XData',x(i),'YData',z(i));

    set(h_3d,'XData',x(1:i),'YData',y(1:i),'ZData',z(1:i));
    set(h_3d_pt,'XData',x(i),'YData',y(i),'ZData',z(i));

    %% ===== VELOCITY =====
    set(h_v,'XData',t(1:i),'YData',v_norm(1:i));
    set(h_vx,'XData',t(1:i),'YData',vx(1:i));
    set(h_vy,'XData',t(1:i),'YData',vy(1:i));
    set(h_vz,'XData',t(1:i),'YData',vz(1:i));

    drawnow;

    %% ===== SAVE VIDEO =====
    f1 = getframe(fig1);
    f2 = getframe(fig2);
    f3 = getframe(fig3);
    f4 = getframe(fig4);
    f5 = getframe(fig5);
    f6 = getframe(fig6);
    f7 = getframe(fig7);

    img1 = imresize(f1.cdata,[480 640]);
    img2 = imresize(f2.cdata,[480 640]);
    img3 = imresize(f3.cdata,[480 640]);
    img4 = imresize(f4.cdata,[480 640]);
    img5 = imresize(f5.cdata,[480 640]);
    img6 = imresize(f6.cdata,[480 640]);
    img7 = imresize(f7.cdata,[480 640]);
    blank = uint8(255*ones(480,640,3));
    combined = [img1 img2 img3;
                img4 img5 img6;
                img7 blank blank];
    writeVideo(vout,combined);
end

close(vout);

disp(['Video saved successfully: ', video_path]);
