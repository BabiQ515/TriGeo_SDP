clear all;clc
%% 进行仿真验证：通过添加不同噪声实现

x = '0.22'
sigma =0.22;
T_se = [0.998932   0.0461683 -0.00171572     94.8291;
    0.00340139  -0.0364577    0.999329     29.2157;
    0.0460748   -0.998268  -0.0365758     127.671;
    0           0           0           1];
T_wb = [  0.853306 -0.0020276  -0.521407   -27.0083;
    0.521297  0.0242305   0.853031   -501.737;
    0.0109044  -0.999704   0.021733    122.137;
    0          0          0          1];
T_part = inv(T_wb);
folder = '.\duck\';
addpath(folder);
fileDir = folder;
load Joint_angle_duck.mat
angles = Joint_angle;
origin_point = load('.\duck\duck.txt');
fileName_model = '.\duck\duck.txt';
ind = [5 6 17 26 27 28 30];

if norm(T_se(1:3,1:3)*T_se(1:3,1:3)'-eye(3))>1e-1
    Ry = Schmidt_orthogonalization(T_se(1:3,1:3));
    T_se = [Ry, T_se(1:3,end); zeros(1,3), 1];
end

if norm(T_part(1:3,1:3)*T_part(1:3,1:3)'-eye(3))>1e-1
    Ry = Schmidt_orthogonalization(T_part(1:3,1:3));
    T_part = [Ry, T_part(1:3,end); zeros(1,3), 1];
end
angleset = angles;
Num_p = 30;  % 采集点云数量

j = 1;
for i = 1:Num_p
    a = find(i==ind);
    if isempty(a)
    fileName = [fileDir, num2str(i), '.txt'];
    q = load(fileName_model);
    p = load(fileName);
    Pc_set{1,j} = p;
    Q_set{1,j} = q(:,1:3);
    T_s = zhengyundongxue((angleset(i,:)),6);     
    p_ci = inv(T_part*T_s*T_se)*[q ones(size(p,1),1)]';
    Pc_set{1,j} = p_ci(1:3,:)';
    j=j+1;
    end
end
angleset(ind,:) = [];

 

%% 机器人增加噪声

D_a0  = [2.07306990532298e-04	8.97616878090651e-04	-1.13689862450231e-04	5.05614375177528e-04	1.03910036984786e-04	2.38641579781957e-04];
D_alpha0  = [2.83489205057077e-04	-9.93869425145363e-04	4.76908411336674e-04	1.26765424782303e-04	2.00091131449876e-04	6.77741486516017e-04];
D_d0 = [6.90421460310313e-04	-7.57195388449197e-04	4.23741277563461e-04	1.66263000744868e-04	-7.27223797373059e-04	5.04830346991329e-04];
D_theta0 = [2.92733007244652e-04	2.38323728003675e-04	5.86142380242168e-04	-6.70711541202670e-04	3.02310753999870e-04	1.21018374393998e-04];

%% ---------T_se_new---------------
theta_max = sigma; % Upper bound for rotational noise in degrees (0.1°)
l_max = sigma;    % Upper bound for translational noise in mm (0.1 mm)
theta = rand * (theta_max * pi / 180); % Convert degrees to radians
k_r = rand(3, 1);
k_r = k_r / norm(k_r); % Normalize to unit vector
R_0i = eye(3); % Initial rotation matrix (identity for simplicity)
R_i = R_0i * (eye(3) + sin(theta) * skew(k_r) + (1 - cos(theta)) * (k_r * k_r'));
t_0i = [0; 0; 0]; % Initial translation (can be adjusted)
t_i = t_0i + l_max * (2 * rand(3, 1) - 1);
R_se  = T_se(1:3,1:3)*R_i;
t_se = T_se(1:3,end)  + t_i;
T_se_new = eye(4);
T_se_new(1:3,1:3) = R_se; T_se_new(1:3,end) = t_se;
%% -------------------------------
%% ---------T_part_new------------
theta_max = sigma; % Upper bound for rotational noise in degrees (0.1°)
l_max = sigma;    % Upper bound for translational noise in mm (0.1 mm)
theta = rand * (theta_max * pi / 180); % Convert degrees to radians
k_r = rand(3, 1);
k_r = k_r / norm(k_r); % Normalize to unit vector
R_0i = eye(3); % Initial rotation matrix (identity for simplicity)
R_i = R_0i * (eye(3) + sin(theta) * skew(k_r) + (1 - cos(theta)) * (k_r * k_r'));
t_0i = [0; 0; 0]; % Initial translation (can be adjusted)
t_i = t_0i + l_max * (2 * rand(3, 1) - 1);
R_part  = T_part(1:3,1:3)*R_i;
t_part = T_part(1:3,end)  + t_i;
T_part_new = eye(4);
T_part_new(1:3,1:3) = R_part; T_part_new(1:3,end) = t_part;
%% -------------------------------
 switch x
     case '0.01'
         save('simulate_T_0.01new.mat', 'T_se_new', 'T_part_new'); %% 实际是0.1
     case '0.02'
         save('simulate_T_0.02new.mat', 'T_se_new', 'T_part_new');
     case '0.04'
         save('simulate_T_0.04new.mat', 'T_se_new', 'T_part_new');
     case '0.06'
         save('simulate_T_0.06new.mat', 'T_se_new', 'T_part_new');
     case '0.08'
         save('simulate_T_0.08new.mat', 'T_se_new', 'T_part_new');
     case '0.1'
         save('simulate_T_0.1new.mat', 'T_se_new', 'T_part_new');
     case '0.12'
         save('simulate_T_0.12new.mat', 'T_se_new', 'T_part_new');
     case '0.11'
         save('simulate_T_0.11new.mat', 'T_se_new', 'T_part_new');
     case '0.03'
         save('simulate_T_0.03new.mat', 'T_se_new', 'T_part_new');
     case '0.05'
         save('simulate_T_0.05new.mat', 'T_se_new', 'T_part_new');
     case '0.07'
         save('simulate_T_0.07new.mat', 'T_se_new', 'T_part_new');
      case '0.09'
         save('simulate_T_0.09new.mat', 'T_se_new', 'T_part_new');
     case '0.13'
         save('simulate_T_0.13new.mat', 'T_se_new', 'T_part_new');
     case '0.14'
         save('simulate_T_0.14new.mat', 'T_se_new', 'T_part_new');
     case '0.15'
         save('simulate_T_0.15new.mat', 'T_se_new', 'T_part_new');
     case '0.16'
         save('simulate_T_0.16new.mat', 'T_se_new', 'T_part_new');
     case '0.17'
         save('simulate_T_0.17new.mat', 'T_se_new', 'T_part_new');
     case '0.18'
         save('simulate_T_0.18new.mat', 'T_se_new', 'T_part_new');
     case '0.19'
         save('simulate_T_0.19new.mat', 'T_se_new', 'T_part_new');
     case '0.2'
         save('simulate_T_0.2new.mat', 'T_se_new', 'T_part_new');
     case '0.22'
         save('simulate_T_0.22new.mat', 'T_se_new', 'T_part_new');
 end


simulate_pose(angleset,T_se_new,T_part_new,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,fileDir,x)
simulate_line(angleset,T_se_new,T_part_new,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,fileDir,x)
%% 生成仿真数据中T_se为名义手眼矩阵；T_wb为机器人-世界坐标系； angles为机器人关节角度；
%% 机器人
disp('完成数据仿真!')