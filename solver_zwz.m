clear all;clc
%% run posecon.m  && linenew 2025051
% L2正则（岭回归）：倾向于让所有变量的值较小，抑制参数过大。
% L1正则（Lasso）：促使部分变量变为零，实现变量选择（自动“去掉”不重要的参数）。
x = 'duck';
switch x
 
    case 'duck'
        T_se = [0.998932   0.0461683 -0.00171572     94.8291;
            0.00340139  -0.0364577    0.999329     29.2157;
            0.0460748   -0.998268  -0.0365758     127.671;
            0           0           0           1];
        T_wb = [  0.853306 -0.0020276  -0.521407   -27.0083;
            0.521297  0.0242305   0.853031   -501.737;
            0.0109044  -0.999704   0.021733    122.137;
            0          0          0          1];
        T_part = inv(T_wb);

        load Joint_angle_duck_check.mat
        angles = Joint_angle_duck_check;
        fileDir = '.\duck\';
        origin_point = load('.\duck\duck.txt');
        load data_result_duck.mat %% 点对 Mi_set  Dset
        load linecon_duck.mat %% 直线夹角 ML_set  DLset
        load anglecon_duck_new.mat %% 直线 ML_set  DLset
end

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



lambda =  1e-2;  lambda2 = 1e-1; % 正则化因子，控制稀疏性程度



% cvx_precision best
% cvx_solver SDPT3 % SeDuMi  SDPT3
% cvx_solver_settings('maxit', 2000, 'gaptol', 1e-10, 'inftol', 1e-10, 'feastol', 1e-10, 'printlevel', 2);

t0 = clock;

cvx_precision high
% cvx_solver Mosek
cvx_solver SeDuMi % SeDuMi  SDPT3
cvx_solver_settings( ...
    'MSK_IPAR_INTPNT_MAX_ITERATIONS', 5000, ...
    'MSK_DPAR_INTPNT_CO_TOL_REL_GAP', 1e-18, ...
    'MSK_DPAR_INTPNT_CO_TOL_PFEAS', 1e-18, ...
    'MSK_DPAR_INTPNT_CO_TOL_DFEAS', 1e-18, ...
    'MSK_IPAR_LOG', 10 ...
    );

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

if  strcmpi(x,'Hexagon')  
    minimize(lambda2*(u+u3) + lambda * sum(abs(ti)) + u1+u4 + 100*trace(S2) + 100*trace(S2));%% Hexagon需要用这个计算
else
    minimize(lambda2*(u+u3) +  10^-4*u5  + lambda * sum(abs(ti)) + u1+u4 + 10*trace(S2) + 10*trace(S2));%% 正则化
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
t2 =clock;
tol = 1e-3;
maxit = 10000;
lambda = 0.01; % Initial guess, tune via L-curve
% Regularized LSQR with preconditioning
[m, n] = size(Mi_set);
I = eye(n);
A_aug = [Mi_set; lambda * I];
b_aug = [Dset; zeros(n, 1)];
M = diag(1./sqrt(diag(Mi_set' * Mi_set))); % Diagonal preconditioner
[X_LS, flag, relres, iter] = lsqr(A_aug, b_aug, tol, maxit, [], M);
t3 = clock;
run_time_LS = etime(t3, t2)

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
% [x_ls, flag] = lsqr(Mi_set, Dset,1e-8,1000);
t4 =clock;
x_ls = zeros(36,1);
M = Mi_set;
D = Dset;
lambda2 =0.01;
% lambda2 =0.0;
switch x
    case 'Hexagon'
        lambda =  1e-1;  lambda2 = 1; % 正则化因子，控制稀疏性程度
    case 'duck'
        lambda =  1e-2;  lambda2 = 1; % 正则化因子，控制稀疏性程度
    case 'cat'
        lambda =  1e-2;  lambda2 = 1;% 正则化因子，控制稀疏性程度
    case 'jixie'
        lambda =  1e-1;  lambda2 = 1;% 正则化因子，控制稀疏性程度
end

x0 = x_ls;      % 初始解
cost_func = @(X) lambda * norm(M * X - D)^2+ lambda2 * sum(abs(X));
lb = []; ub = [];

% 优化选项
options = optimoptions('fmincon', ...
    'Display', 'iter', ...
    'Algorithm', 'interior-point', ...
    'MaxFunctionEvaluations', 300, ...
    'SpecifyObjectiveGradient', false);

[X_gn, fval] = fmincon(cost_func, x0, [], [], [], [], lb, ub, [], options);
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
t6 = clock;
lambda = 0.01; lambda2 =0.1;
[X_QP, info] = solve_tv_lsq(Mi_set, Dset, lambda,lambda2,struct('Display','iter'));   %%效果很好
t7 = clock;
run_time_QP = etime(t7, t6)
run_time = [run_time_GN run_time_LS  run_time_QP run_time_pro ]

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

% 构造文件夹路径
folder_path = ['./',x];
if ~exist(folder_path, 'dir')
    mkdir(folder_path);  % 如果文件夹不存在，则创建
end
if strcmp(x,'simulate_0.01') || strcmp(x,'simulate_0.02') ...
        || strcmp(x,'simulate_0.04') || strcmp(x,'simulate_0.06')|| strcmp(x,'simulate_0.08')...
        || strcmp(x,'simulate_0.12') || strcmp(x,'simulate_0.14')|| strcmp(x,'simulate_0.16')|| strcmp(x,'simulate_1.2')...
        ||strcmp(x,'simulate_5') ||strcmp(x,'simulate_0.5')

    pos_pro=zeros(size(angles,1),1);  vec_pro=[];  pos_LS=[];  vec_LS=[];   pos_gn=[];  vec_gn=[];
    pos_QP=[];  vec_QP=[];
    for iii= 1:size(angles,1)
        T_s = forwardkinematicnew((angles(iii,:)), D_theta, D_d, D_a, D_alpha,6);
        Ai = forwardkinematicnew((angles(iii,:)),D_theta2,D_d2,D_a2,D_alpha2,6);
        Aj = forwardkinematicnew((angles(iii,:)),D_theta3,D_d3,D_a3,D_alpha3,6);
        Ak = forwardkinematicnew((angles(iii,:)),D_theta4,D_d4,D_a4,D_alpha4,6);
        T_o = forwardkinematicnew((angles(iii,:)),D_theta0,D_d0,D_a0,D_alpha0,6);

        MP_pro =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew*T_s*Trans_senew;
        MPw_LS =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew2*Ai*Trans_senew2;
        MPw_gn =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew3*Aj*Trans_senew3;
        MPw4_QP =inv(XActual)*inv(T_o)*inv(YActual)*Trans_partnew4*Ak*Trans_senew4;

        pos_pro(iii) = tranerror(MP_pro, eye(4));
        pos_LS(iii) = tranerror(MPw_LS, eye(4));
        pos_gn(iii) = tranerror(MPw_gn, eye(4));
        pos_QP(iii) = tranerror(MPw4_QP, eye(4));

        vec_pro(iii) = roterror(MP_pro, eye(4));
        vec_LS(iii) = roterror(MPw_LS, eye(4));
        vec_gn(iii) = roterror(MPw_gn, eye(4));
        vec_QP(iii) = roterror(MPw4_QP, eye(4));
    end
    disp("-----pos_pro-------pos_LS---------pos_gn--------pos_QP------")
    pos_mean = [mean(pos_pro)  mean(pos_LS) mean(pos_gn) mean(pos_QP) ]
    disp("-----vec_pro-------vec_LS---------vec_gn--------vec_QP------")
    vec_mean = [mean(vec_pro)  mean(vec_LS) mean(vec_gn) mean(vec_QP) ]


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

    folder_path = ['./',x];
    filename = [folder_path,'/', x,  'rot_tran_error.mat'];

    disp("xyzError_pro:")
    disp(xyzError_pro)

    disp("xyzError_LS:")
    disp(xyzError_LS)

    disp("xyzError_gn:")
    disp(xyzError_gn)

    disp("xyzError_QP:")
    disp(xyzError_QP)
else



    % 构造文件夹路径
    folder_path = ['./',x];
    if ~exist(folder_path, 'dir')
        mkdir(folder_path);  % 如果文件夹不存在，则创建
    end

  Num_p = 20;




    for ii = 1:Num_p
            ind0 = (11:15);

        a = find(ii==ind0);
        if isempty(a)
                fileName = [fileDir, num2str(ii+30), '.txt'];
                scan_point = load(fileName);
            T_s = forwardkinematicnew((angles(ii,:)),D_theta,D_d,D_a,D_alpha,6);
            Ai = forwardkinematicnew((angles(ii,:)),D_theta2,D_d2,D_a2,D_alpha2,6);
            Aj = forwardkinematicnew((angles(ii,:)),D_theta3,D_d3,D_a3,D_alpha3,6);
            Ak = forwardkinematicnew((angles(ii,:)),D_theta4,D_d4,D_a4,D_alpha4,6);
            MP = [scan_point ones(size(scan_point,1),1)]';
            MPw = Trans_partnew*T_s*Trans_senew*MP;
            MPo = Trans_partnew2*Ai*Trans_senew2*MP;
            MPj = Trans_partnew3*Aj*Trans_senew3*MP;
            MPk = Trans_partnew4*Ak*Trans_senew4*MP;
            figure(ii); axis equal;hold on
            scatter3(origin_point(:,1),origin_point(:,2),origin_point(:,3),'.r');hold on;axis equal
            scatter3(MPw(1,:),MPw(2,:),MPw(3,:),'.g');hold on;axis equal
 
            filename = [folder_path,'/', x, num2str(ii), '_proposed.ply'];
            ptCloud = pointCloud(MPw(1:3,:)');
            pcwrite(ptCloud, filename, 'Encoding', 'ascii');

            filename = [folder_path,'/',x, num2str(ii), '_LS.ply'];
            ptCloud = pointCloud(MPo(1:3,:)');
            pcwrite(ptCloud, filename, 'Encoding', 'ascii');

            filename = [folder_path,'/',x, num2str(ii), '_GN.ply'];
            ptCloud = pointCloud(MPj(1:3,:)');
            pcwrite(ptCloud, filename, 'Encoding', 'ascii');

            filename = [folder_path,'/',x, num2str(ii), '_LQP.ply'];
            ptCloud = pointCloud(MPk(1:3,:)');
            pcwrite(ptCloud, filename, 'Encoding', 'ascii');
 
            distances = calculate_Dis (origin_point,MPw(1:3,:)');
            opts = struct('k', 10, 'sigma', [], 'min_sv', 1e-3, 'display', 'on');
 
            distances2 = calculate_Dis (origin_point,MPo(1:3,:)');
 
            distances3 = calculate_Dis (origin_point,MPj(1:3,:)');
 
            distances4 = calculate_Dis (origin_point,MPk(1:3,:)');
            %% 误差分布

            MPi_pro{ii} = [MPw(1:3,:)' distances]; %% proposed
            MPi_LS{ii} = [MPo(1:3,:)' distances2]; %% LS
            MPi_GN{ii} = [MPj(1:3,:)' distances3]; %% GN
            MPi_LQP{ii} = [MPk(1:3,:)' distances4]; %% QP

            mean_ours = std(distances);
            mean_old = std(distances2);
            mean_gn = std(distances3);
            mean_QP = std(distances4);

            errors = [errors;mean_old - mean_ours];
            min_ours = mean(distances);
            min_old = mean(distances2);
            errors_min = [errors_min;min_old - min_ours];
            min_gn = mean(distances3);
            min_qp = mean(distances4);

            min_p = [min_p;min_ours];
            min_b = [min_b;min_old];
            min_QP = [min_QP;min_qp];
            means_pro =[means_pro;mean_ours];
            means_ben =[means_ben;mean_old];
            min_g = [min_g;min_gn];
            means_g =[means_g;mean_gn];
            means_QP =[means_QP;mean_QP];
        end
 

    end
 
  average_value = [min_p min_g min_b,min_QP];  %% 平均值
  std_value = [means_pro means_g means_ben means_QP];  %% 方差

T = table( ...
    [average_value(1,1); std_value(1,1)], ...
    [average_value(1,2);  std_value(1,2)], ...
    [average_value(1,3);   std_value(1,3)], ...
    [average_value(1,4);   std_value(1,4)], ...
    'RowNames', {'Mean','Variance'}, ...
    'VariableNames', {'proposed','GN','LS','QP'} ...
);

disp(T);
 

end


 



