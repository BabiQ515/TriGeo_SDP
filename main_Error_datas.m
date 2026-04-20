% 添加噪声
% 读取Q点云数据
clear all;clc

x = 'simulate_0.02';

Q = load('D:\个人资料\小论文\参数辨识\calibration\calibration\jixie1\jixie.txt');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%不同数量集

% [XActual, YActual] = InitializeXY(opt_XY);
XActual = [ 0.998924  0.0463597 0.00103711    95.1768
    0.00064296 -0.0362103   0.999344    29.7134
    0.0463668  -0.998268 -0.0362011    128.232
    0          0          0          1];
T_wb = [-0.00354294    0.999993  0.00139592    -31.5143
    0.999961  0.00355414 -0.00809835    -505.187
    -0.00810325  0.00136718   -0.999966     127.602
    0           0           0           1];
YActual = inv(T_wb);

save XActual_0.03.mat XActual  
save YActual_0.03.mat YActual 
%% 加载机器人关节角
load Joint_angle.mat
%% 机器人dh参数先不加噪声
D_theta0 = [0 0 0 0 0 0];D_d0 = [0 0 0 0 0 0];D_alpha0 = [0 0 0 0 0 0];D_a0 = [0 0 0 0 0 0];
%% 求解相机坐标系中P值
Qi = [Q ones(size(Q,1),1)];

%% ------------------------
for ii = 1:size(angles,1)
    T_s = forwardkinematicnew((angles(ii,:)),D_theta0,D_d0,D_a0,D_alpha0,6);
    Tw =  YActual*T_s*XActual;
    Pi = inv(Tw)*Qi';
    Pc_set{ii} = Pi(1:3,:)';
    Q_set{ii} = Q;
end

%% ------添加机器人噪声-------------
[D_theta0, D_d0, D_alpha0, D_a0]= add_noise_dh(0.00,0.00,0.00,0.00);

% for ii = 1: size(angles,1)
    A  = addSE3Noise(XActual, 0.02, 0.02,0.02,0.02);% T rot_sig2 tran_sig2 rot_mu tran_mu
    B  = addSE3Noise(YActual, 0.02, 0.02,0.02,0.02);
% end

%% 生成噪声
 
 

folder_path = ['./',x];
if ~exist(folder_path, 'dir')
    mkdir(folder_path);  % 如果文件夹不存在，则创建
end

filename = [folder_path,'/Pc_set_', x,  '.mat'];
save(filename, 'Pc_set');

filename = [folder_path,'/Q_set_', x,  '.mat'];
save(filename, 'Q_set');

filename = [folder_path,'/dh_', x,  '.mat'];
save(filename, 'D_theta0', 'D_d0', 'D_alpha0', 'D_a0');
% sigma_rot: 旋转部分的标准差(rad)
% sigma_trans: 平移部分的标准差(m/m)


%% X Y噪声
filename1 = [folder_path,'/data_result_', x,  '.mat'];
filename2 = [folder_path,'/linecon_', x,  '.mat'];


% load XActual_0.03.mat  %% 真实X
% load YActual_0.03.mat  %% 真实Y
% load Joint_angle.mat
% simulate_pose(angles,A,B,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,filename1)   %% 点约束
% x = 'simulate_0.02';  
% folder_path = ['./',x];
% if ~exist(folder_path, 'dir')
%     mkdir(folder_path);  % 如果文件夹不存在，则创建
% end
% filename = [folder_path,'/AB_', x,  '.mat'];
% load(filename, 'A', 'B');
% filename = [folder_path,'/Pc_set_', x,  '.mat'];
% load(filename, 'Pc_set');
% filename = [folder_path,'/Q_set_', x,  '.mat'];
% load(filename, 'Q_set');
% filename = [folder_path,'/dh_', x,  '.mat'];
% load(filename, 'D_theta0', 'D_d0', 'D_alpha0', 'D_a0');
% load Joint_angle.mat
% filename1 = [folder_path,'/data_result_', x,  '.mat'];
% filename2 = [folder_path,'/linecon_', x,  '.mat'];

simulate_pose(angles,A,B,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,filename1)   %% 点约束
simulate_line(angles,A,B,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,filename2);  %% 直线约束

filename = [folder_path,'/AB_', x,  '.mat'];
save(filename, 'A', 'B');
 





% function A_noisy = add_SE3_noise(A, mu, sigma2)
%     sigma = sqrt(sigma2);   % 方差转标准差
%     xi = mu + sigma * randn(6, 1);  % 高斯扰动：旋转+平移
% 
%     omega = xi(1:3);
%     v = xi(4:6);
% 
%     Omega = [    0,       -omega(3),  omega(2);
%               omega(3),     0,      -omega(1);
%              -omega(2),  omega(1),      0      ];
% 
%     xi_hat = [Omega, v; 0 0 0 0];
% 
%     DeltaT = expm(xi_hat);      % 在 SE(3) 上扰动
%     A_noisy = DeltaT * A;       % 添加扰动
% end

function [D_theta0, D_d0, D_alpha0, D_a0]= add_noise_dh(sigma_rot2, sigma_trans2,mu_rot,mu_trans)
% sigma_rot: 旋转部分的标准差(rad)
% sigma_trans: 平移部分的标准差(m/m)
 sigma_rot = sigma_rot2;  sigma_trans = sigma_trans2;   
% 生成李代数空间的噪声
w = mu_rot+ sigma_rot * randn(6,2);  % 旋转部分
v = mu_trans + sigma_trans * randn(6,2); % 平移部分


D_theta0 = w(:,1)';D_d0 = v(:,1)';
D_alpha0 = w(:,2)';D_a0 = v(:,2)'; 
 
end



function T_noisy = addSE3Noise(T, sigma_rot2, sigma_trans2,mu_rot,mu_trans)
% sigma_rot: 旋转部分的标准差(rad)
% sigma_trans: 平移部分的标准差(m/m)
 sigma_rot = sigma_rot2;  sigma_trans = sigma_trans2;   
% 生成李代数空间的噪声
w = mu_rot+ sigma_rot * randn(3,1);  % 旋转部分
v = mu_trans + sigma_trans * randn(3,1); % 平移部分

% 组合成se(3)李代数元素
xi = [w; v];

% 使用指数映射将噪声映射到SE(3)
noise_SE3 = expm(se3_vec(xi));

% 左乘或右乘噪声（取决于需求）
% T_noisy = noise_SE3 * T;  % 左乘
% 或
T_noisy = T * noise_SE3;  % 右乘
end








 