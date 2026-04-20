clear all;clc
%% run posecon.m  && linenew 2025051
x = 'simulate_0.19';
x = 'simulate_0.22';
D_theta0 = [2.92733007244652e-04	2.38323728003675e-04	5.86142380242168e-04	-6.70711541202670e-04	3.02310753999870e-04	1.21018374393998e-04];
D_d0 = [6.90421460310313e-04	-7.57195388449197e-04	4.23741277563461e-04	1.66263000744868e-04	-7.27223797373059e-04	5.04830346991329e-04];
D_alpha0  = [2.83489205057077e-04	-9.93869425145363e-04	4.76908411336674e-04	1.26765424782303e-04	2.00091131449876e-04	6.77741486516017e-04];
D_a0  = [2.07306990532298e-04	8.97616878090651e-04	-1.13689862450231e-04	5.05614375177528e-04	1.03910036984786e-04	2.38641579781957e-04];

load Joint_angle_duck_check.mat
angles = Joint_angle_duck_check;
XActual =[0.998932   0.0461683 -0.00171572     94.8291;
    0.00340139  -0.0364577    0.999329     29.2157;
    0.0460748   -0.998268  -0.0365758     127.671;
    0           0           0           1];
YActual = [0.853305367273116	0.521296890024885	0.0109043500186705	283.268440463108
    -0.00202755708950237	0.0242305372567624	-0.999704683478555	134.203527127476
    -0.521407075852245	0.853031574570792	0.0217330195284160	411.260778597543
    0	0	0	1];


switch x
    case 'simulate_0.01'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.01.mat'
        load linecon_simulate_0.01.mat;
        load anglecon_simulate_0.01.mat;
        load data_result_simulate_0.01.mat;

    case 'simulate_0.02'
        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);
        end
        load 'simulate_T_0.02.mat'
        load linecon_simulate_0.02.mat;
        load anglecon_simulate_0.02.mat;
        load data_result_simulate_0.02.mat;
    case 'simulate_0.04'
        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.04.mat'
        load linecon_simulate_0.04.mat;
        load anglecon_simulate_0.04.mat;
        load data_result_simulate_0.04.mat;
    case 'simulate_0.06'
        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.06.mat'
        load linecon_simulate_0.06.mat;
        load anglecon_simulate_0.06.mat;
        load data_result_simulate_0.06.mat;
    case 'simulate_0.08'
        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.08.mat'
        load linecon_simulate_0.08.mat;
        load anglecon_simulate_0.08.mat;
        load data_result_simulate_0.08.mat;
    case 'simulate_0.1'
        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.1.mat'
        load linecon_simulate_0.1.mat;
        load anglecon_simulate_0.1.mat;
        load data_result_simulate_0.1.mat;

    case 'simulate_0.12'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.12.mat'
        load linecon_simulate_0.12.mat;
        load anglecon_simulate_0.12.mat;
        load data_result_simulate_0.12.mat;
    case 'simulate_0.11'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.11.mat'
        load linecon_simulate_0.11.mat;
        load anglecon_simulate_0.11.mat;
        load data_result_simulate_0.11.mat;

    case 'simulate_0.05'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.05.mat'
        load linecon_simulate_0.05.mat;
        load anglecon_simulate_0.05.mat;
        load data_result_simulate_0.05.mat;
    case 'simulate_0.03'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.03.mat'
        load linecon_simulate_0.03.mat;
        load anglecon_simulate_0.03.mat;
        load data_result_simulate_0.03.mat;
    case 'simulate_0.07'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.07.mat'
        load linecon_simulate_0.07.mat;
        load anglecon_simulate_0.07.mat;
        load data_result_simulate_0.07.mat;
    case 'simulate_0.09'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.09.mat'
        load linecon_simulate_0.09.mat;
        load anglecon_simulate_0.09.mat;
        load data_result_simulate_0.09.mat;
    case 'simulate_0.13'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.13.mat'
        load linecon_simulate_0.13.mat;
        load anglecon_simulate_0.13.mat;
        load data_result_simulate_0.13.mat;
    case 'simulate_0.14'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.14.mat'
        load linecon_simulate_0.14.mat;
        load anglecon_simulate_0.14.mat;
        load data_result_simulate_0.14.mat;
    case 'simulate_0.15'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.15.mat'
        load linecon_simulate_0.15.mat;
        load anglecon_simulate_0.15.mat;
        load data_result_simulate_0.15.mat;
    case 'simulate_0.16'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.16.mat'
        load linecon_simulate_0.16.mat;
        load anglecon_simulate_0.16.mat;
        load data_result_simulate_0.16.mat;
    case 'simulate_0.17'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.17.mat'
        load linecon_simulate_0.17.mat;
        load anglecon_simulate_0.17.mat;
        load data_result_simulate_0.17.mat;
    case 'simulate_0.18'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.18.mat'
        load linecon_simulate_0.18.mat;
        load anglecon_simulate_0.18.mat;
        load data_result_simulate_0.18.mat;
    case 'simulate_0.19'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.19.mat'
        load linecon_simulate_0.19.mat;
        load anglecon_simulate_0.19.mat;
        load data_result_simulate_0.19.mat;

 
    case 'simulate_0.2'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.2.mat'
        load linecon_simulate_0.2.mat;
        load anglecon_simulate_0.2.mat;
        load data_result_simulate_0.2.mat;
    case 'simulate_0.22'

        folder_path = ['./',x];
        if ~exist(folder_path, 'dir')
            mkdir(folder_path);  % 如果文件夹不存在，则创建
        end
        load 'simulate_T_0.2.mat'
        load linecon_simulate_0.22new.mat;
        load anglecon_simulate_0.22new.mat;
        load data_result_simulate_0.22new.mat;
end
T_se = T_se_new;
T_part = T_part_new;
if norm(T_se(1:3,1:3)*T_se(1:3,1:3)'-eye(3))>1e-1
    Ry = Schmidt_orthogonalization(T_se(1:3,1:3));
    T_se = [Ry, T_se(1:3,end); zeros(1,3), 1];
end

if norm(T_part(1:3,1:3)*T_part(1:3,1:3)'-eye(3))>1e-1
    Ry = Schmidt_orthogonalization(T_part(1:3,1:3));
    T_part = [Ry, T_part(1:3,end); zeros(1,3), 1];
end


[u1,w,v]=svd(Mi_set);
A1 = u1'*Dset;
R1 = w*v';
R1 = R1(1:36,:);
rho1 = A1(1:36,:);
rho2 = A1(37:end,:);

[u1,w,v]=svd(ML_set);
A1_L = u1'*(DLset);
R1_L = w*v';
R1_L = R1_L(1:36,:);
rho1_L = A1_L(1:36,:);
rho2_L = A1_L(37:end,:);

%% 添加直线相等约束
[u1,w,v]=svd(-Mlen_set);
A1_Len = u1'*(Dlen_set);
R1_Len = w*v';
R1_Len = R1_Len(1:36,:);
rho1_Len = A1_Len(1:36,:);
rho2_Len = A1_Len(37:end,:);


lambda = 1e-3;  lambda2 = 1e-1;
switch x
    case 'simulate_0.01'
        % lambda =  1e-2;  lambda2 = 1e-2;  %% 比较好
        lambda = 1e-3; lambda2 =1e-1;
    case 'simulate_0.02'
        lambda = 1e-1; lambda2 =1e-1;
    case 'simulate_0.04'
        lambda =  1e-3;  lambda2 = 1e-1;
    case 'simulate_0.06'
        lambda =  1e-3;  lambda2 = 1e-1;
    case 'simulate_0.08'
        lambda =  1e-3;  lambda2 = 1e-1;
    case 'simulate_0.12'
        lambda =  1e-3;  lambda2 = 1e-1;
    case 'simulate_0.05'
        lambda =  1e-1;  lambda2 = 1e-1;
    case 'simulate_0.07'
        lambda =  1e-3;  lambda2 = 1e-1;
    case 'simulate_0.19'
        lambda =  1e-3;  lambda2 = 1e-3;
    case 'simulate_0.22'
        lambda =  1e-3;  lambda2 = 1e-3;
end

t0 = clock;
cvx_precision high
% cvx_solver Mosek
cvx_quiet(true)
cvx_solver SeDuMi % SeDuMi  SDPT3
cvx_solver_settings( ...    
    'MSK_IPAR_INTPNT_MAX_ITERATIONS', 5000, ...  
   'MSK_IPAR_LOG', 10);

cvx_begin SDP
variable y0(36)
variable u0
variable u1
variable u2
variable u
variable u3
variable u4
variable u5
variable S2(3,3) symmetric
variable S1(3,3) symmetric
variable ti(36)
Rpart = T_part(1:3,1:3)*(eye(3)-[  0   -y0(6)  y0(5);y0(6)  0    -y0(4);-y0(5) y0(4)   0]);
Rse = T_se(1:3,1:3)*(eye(3)-[  0   -y0(33)  y0(32);y0(33)  0    -y0(31);-y0(32) y0(31)   0]);

U1 = [u - norm(rho2)^2,   (R1*y0 - rho1)';...
    R1*y0 - rho1, eye(36);];
U2 = [u3 - norm(rho2_L)^2,   (R1_L*y0 - rho1_L)';...
    R1_L*y0 - rho1_L, eye(36);];

U0 = [u5 - norm(rho2_Len)^2,   (R1_Len*y0 - rho1_Len)';...
    R1_Len*y0 - rho1_Len, eye(36);]; % 直线约束

U3 = [u1+3 vec(Rpart)';...
    vec(Rpart) eye(9)];
U4 = [u4+3 vec(Rse)';...
    vec(Rse) eye(9)];

if  strcmpi(x,'simulate_0.08') || strcmpi(x,'simulate_0.12') || strcmpi(x,'simulate_0.07') || strcmpi(x,'simulate_0.11')|| strcmpi(x,'simulate_0.1')|| strcmpi(x,'simulate_0.19')
    minimize(lambda2*(u+u3) + 10^4*u3 +  10^-4*u5   + lambda * sum(abs(ti)) + 100*(u1+u4));
else
    minimize(lambda2*(u+u3) + 10^4*u3 +  100*u5   + lambda * sum(abs(ti)) + 100*(u1+u4));
end

subject to
u >= 0;     % Prevent unboundedness
u3 >= 0;    % Prevent unboundedness
if ~strcmpi(x,'Hexagon')
    U0>=0;
end
U1>=0;
U2>=0;
U3>=0;
U4>=0;
[eye(3), Rse'; Rse, eye(3) + S2] >= 0;  % 严格正交化
[eye(3), Rpart'; Rpart, eye(3) + S1] >= 0; % 严格正交化
[u2 y0';y0 eye(36)]>=0;
y0> -ti;
y0< ti;
cvx_end

sol = y0;errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[];min_g =[];means_g=[];
D_theta = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew = T_se*(eye(4)-tem1);
t1 = clock;
run_time_pro = etime(t1, t0)
%%  ------最小二乘法-------------------------
% Parameters


t2 = clock;
tol = 1e-3;
maxit = 10000;
lambda = 0.01; % Initial guess, tune via L-curve
% lambda = 0.0;

%% Regularized LSQR with preconditioning
[m, n] = size(Mi_set);
I = eye(n);
A_aug = [Mi_set; lambda * I];
b_aug = [Dset; zeros(n, 1)];
M = diag(1./sqrt(diag(Mi_set' * Mi_set))); % Diagonal preconditioner
[X_LS, flag, relres, iter] = lsqr(A_aug, b_aug, tol, maxit, [], M);
t3 = clock;
run_time_LSQR = etime(t3, t2)

sol = X_LS;
errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[];
D_theta2 = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d2 = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a2 = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha2 = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew2 = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew2 = T_se*(eye(4)-tem1);




%% ----- 高斯-牛顿迭代 --------------------
t4 = clock;
x_ls = zeros(36,1);
M = Mi_set;
D = Dset;
lambda  = 1;
lambda2 = 0.1;
eps_smooth = 1e-8;   % 平滑参数，避免 abs 不可导
x0 = x_ls;   % 初始解

residual_func = @(X) [
    sqrt(lambda) * (M * X - D);
    sqrt(lambda2) * (X.^2 + eps_smooth).^(1/4)
];

options = optimoptions('lsqnonlin', ...
    'Display', 'iter', ...
    'Algorithm', 'levenberg-marquardt', ...
    'MaxIterations', 5000, ...
    'FunctionTolerance', 1e-8, ...
    'StepTolerance', 1e-8);

[X_gn, resnorm, residual, exitflag, output] = lsqnonlin( ...
    residual_func, x0, [], [], options);

sol = X_gn;
errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[]; means_QP =[];min_QP=[];
D_theta3 = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d3 = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a3 = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha3 = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew3 = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew3 = T_se*(eye(4)-tem1);

t5 = clock;
run_time_GN = etime(t5, t4)

%% ------正则化QP-------------------------------
% if strcmp(x,'simulate_0.02') 
    lambda = 0.1; lambda2 =0.0;
% else
%     lambda = 0.01; lambda2 =0.1;
% end
t6 = clock;
[X_QP, info] = solve_tv_lsq(Mi_set, Dset, lambda,lambda2,struct('Display','iter'));   %%效果很好
t7 = clock;
run_time_QP = etime(t7, t6)

run_time = [run_time_GN run_time_LSQR  run_time_QP run_time_pro ]

sol = X_QP;
errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[];
D_theta4 = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d4 = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a4 = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha4 = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew4 = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew4 = T_se*(eye(4)-tem1);

folder_path = ['./',x];
if ~exist(folder_path, 'dir')
    mkdir(folder_path);  % 如果文件夹不存在，则创建
end

    pos_pro=zeros(size(angles,1),1);  vec_pro=[];  pos_LS=[];  vec_LS=[];   pos_gn=[];  vec_gn=[];
    pos_QP=[];  vec_QP=[];
    for iii= 1:size(angles,1)
        T_s = forwardkinematicnew((angles(iii,:)), D_theta, D_d, D_a, D_alpha,6);
        Ai = forwardkinematicnew((angles(iii,:)),D_theta2,D_d2,D_a2,D_alpha2,6);
        Aj = forwardkinematicnew((angles(iii,:)),D_theta3,D_d3,D_a3,D_alpha3,6);
        Ak = forwardkinematicnew((angles(iii,:)),D_theta4,D_d4,D_a4,D_alpha4,6);
        T_o = forwardkinematicnew((angles(iii,:)),D_theta0,D_d0,D_a0,D_alpha0,6);
        T_u = forwardkinematicnew((angles(iii,:)),zeros(1,6),zeros(1,6),zeros(1,6),zeros(1,6),6);

        MP_pro =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew*T_s*Trans_senew;
        MPw_LS =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew2*Ai*Trans_senew2;
        MPw_gn =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew3*Aj*Trans_senew3;
        MPw4_QP =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew4*Ak*Trans_senew4;      
        MPw_un =inv(XActual)*inv(T_o)*inv(YActual)*T_part*T_u*T_se;
 
        pos_pro(iii) = tranerror(MP_pro, eye(4),0.9);
        pos_LS(iii) = tranerror(MPw_LS, eye(4),0.9);
        pos_gn(iii) = tranerror(MPw_gn, eye(4),0.9);
        pos_QP(iii) = tranerror(MPw4_QP, eye(4),0.9);
        pos_un(iii) = tranerror(MPw_un, eye(4),0.9);

        vec_pro(iii) = roterror(MP_pro, eye(4));
        vec_LS(iii) = roterror(MPw_LS, eye(4));
        vec_gn(iii) = roterror(MPw_gn, eye(4));
        vec_QP(iii) = roterror(MPw4_QP, eye(4));
        vec_un(iii) = roterror(MPw_un, eye(4));
    end
    disp("-----pos_pro-------pos_LS---------pos_gn--------pos_QP------")
    pos_mean = [mean(pos_pro)  mean(pos_LS) mean(pos_gn) mean(pos_QP) mean(pos_un)  ]
    disp("-----vec_pro-------vec_LS---------vec_gn--------vec_QP------")
    vec_mean = [mean(vec_pro)  mean(vec_LS) mean(vec_gn) mean(vec_QP) mean(vec_un)]
    pose.poserr = pos_mean;
    pose.vecerr = vec_mean;

    xyzError_pro = getErrorAXYB(Trans_senew, Trans_partnew, XActual, YActual); %% pro
    xyzError_LS = getErrorAXYB(Trans_senew2, Trans_partnew2, XActual, YActual); %% LS
    xyzError_gn = getErrorAXYB(Trans_senew3, Trans_partnew3, XActual, YActual); %% gn
    xyzError_QP = getErrorAXYB(Trans_senew3, Trans_partnew4, XActual, YActual); %% QP
    %% 计算dh参数
    error_theta = ((D_theta+D_theta0).^2).^0.5;
    error_d =((D_d+ D_d0).^2).^0.5;
    error_a = ((D_a+D_a0).^2).^0.5;
    error_alpha = ((D_alpha+D_alpha0).^2).^0.5;
    pro_dh = [error_theta;error_d;error_a;error_alpha];

    error_theta2 = ((D_theta0+D_theta2).^2).^0.5;
    error_d2 =((D_d0+ D_d2).^2).^0.5;
    error_a2 = ((D_a0+D_a2).^2).^0.5;
    error_alpha2 = ((D_alpha0+D_alpha2).^2).^0.5;

    LS_dh = [error_theta2;error_d2;error_a2;error_alpha2];

    error_theta3 = ((D_theta0+D_theta3).^2).^0.5;
    error_d3 =((D_d0+ D_d3).^2).^0.5;
    error_a3 = ((D_a0+D_a3).^2).^0.5;
    error_alpha3 = ((D_alpha0+D_alpha3).^2).^0.5;

    gn_dh = [error_theta3;error_d3;error_a3;error_alpha3];


    error_theta4 = ((D_theta0+D_theta4).^2).^0.5;
    error_d4 =((D_d0+ D_d4).^2).^0.5;
    error_a4 = ((D_a0+D_a4).^2).^0.5;
    error_alpha4 = ((D_alpha0+D_alpha4).^2).^0.5;

    QP_dh = [error_theta4;error_d4;error_a4;error_alpha4];


    dherr.pro = double(pro_dh);    dherr.LS = double(LS_dh);
    dherr.gn = double(gn_dh);      dherr.QP = double(QP_dh);%% 机器人dh参数误差

    xyzError.pro = xyzError_pro;
    xyzError.LS = xyzError_LS;
    xyzError.gn = xyzError_gn; %% 手眼标定、机器人-世界标定
    xyzError.QP = xyzError_QP;



    disp("xyzError_pro:")
    disp(xyzError_pro)

    disp("xyzError_LS:")
    disp(xyzError_LS)

    disp("xyzError_gn:")
    disp(xyzError_gn)

    disp("xyzError_QP:")
    disp(xyzError_QP)


    
% end





