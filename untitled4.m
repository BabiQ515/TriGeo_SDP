clear all;clc
load result.mat %% 
% load ptp.mat
% load resultnew.mat
MS = [Mi_set(:,1:6) Mi_set(:,31:36)];
Ds = Dset;
Mr = Mi_set(:,7:30);
Dr = Dset;
% load result_linenew.mat  %% 新线约束
load line2.mat   %% 旧的线约束
% load pcacons.mat


% [Q2, R2]=qr(Mi_set);
% Q21 = Q2(:,1:36);
% Q22 = Q2(:,37:end);
% R1 = R2(1:36,:);
% rho1 = Q21'*(Dset);
% rho2 = Q22'*(Dset);
% rho2_norm_sqr_wls = norm(rho2)^2;

% [Q21, R21]=qr(MS);
% Q211 = Q21(:,1:12);
% Q221 = Q21(:,13:end);
% R11 = R21(1:12,:);
% rho11 = Q211'*(Ds);
% rho21 = Q221'*(Ds);
% rho21_norm_sqr_wls = norm(rho21)^2;

%% 直线约束
[u1,w,v]=svd(ML_set);
A1 = u1'*DLset;
R2 = w*v';
R12 = R2(1:36,:);
rho12 = A1(1:36,:);
rho22 = A1(37:end,:);
%% pca约束
% [u1,w,v]=svd(Mp_set);
% A1 = u1'*Dpset;
% R2 = w*v';
% R12 = R2(1:36,:);
% rho12 = A1(1:36,:);
% rho22 = A1(37:end,:);


%% 手眼、机器人-世界坐标系误差
[u1,w,v]=svd(MS);
A1 = u1'*Ds;
R1 = w*v';
R11 = R1(1:12,:);
rho11 = A1(1:12,:);
rho21 = A1(13:end,:);
% save ./tmp_Data/calibInput.mat rho1 rho2 R1

%% 全部约束
[u1,w,v]=svd(Mi_set);
A1 = u1'*Dset;
R1 = w*v';
R1 = R1(1:36,:);
rho1 = A1(1:36,:);
rho2 = A1(37:end,:);
n_beta = 36;

cvx_begin SDP
variable y0(36)
variable u0
variable u1
variable u2
variable u
variable u3
variable u4
variable u5
Rpart = T_part(1:3,1:3)*(eye(3)-[  0   -y0(6)  y0(5);y0(6)  0    -y0(4);-y0(5) y0(4)   0]);
Rse = T_se(1:3,1:3)*(eye(3)-[  0   -y0(33)  y0(32);y0(33)  0    -y0(31);-y0(32) y0(31)   0]);
f1 = Rpart(1)^2+Rpart(2)^2+Rpart(3)^2+Rpart(4)^2+Rpart(5)^2+Rpart(6)^2+Rpart(7)^2+Rpart(8)^2+Rpart(9)^2-3; %% 正交矩阵约束
f2 = Rse(1)^2+Rse(2)^2+Rse(3)^2+Rse(4)^2+Rse(5)^2+Rse(6)^2+Rse(7)^2+Rse(8)^2+Rse(9)^2-3; %% 正交矩阵约束
D_theta = ([y0(7) y0(11) y0(15) y0(19) y0(23) y0(27)]);
D_d = [y0(8) y0(12) y0(16) y0(20) y0(24) y0(28)];
D_a = [y0(9) y0(13) y0(17) y0(21) y0(25) y0(29)];
D_alpha = ([y0(10) y0(14) y0(18) y0(22) y0(26) y0(30)]);
x0 = [y0(1:6);y0(31:36)];
x1 = y0(7:30);
% minimize (u0+u2+u1+u+u4+0.1*u5); %% 旋转矩阵约束 初始解约束
minimize (u0+u2+u1+u+u4); %% 这个比较好

cvx_solver SDPT3; %SeDuMi  SDPT3 mosek
subject to
f1<u0;
f2<u2;
y0'*y0< 0.005+u3;
y0<0.03+u1;
u - norm(rho2)^2 - (R1*y0 - rho1)'*(R1*y0 - rho1) >= 0; %% 半正定矩阵约束  
% Schur补定理 右下角的子块 I​​是正定的 左上角块的 Schur补若为正则一定为正定矩阵
%% 分别添加手眼、机器人-世界坐标系、机器人的U>=0
u4 - norm(rho21)^2-(R11*x0 - rho11)'*(R11*x0 - rho11) >= 0; % 手眼、机器人-世界坐标系约束
u5 - norm(rho22)^2-(R12*y0 - rho12)'*(R12*y0 - rho12) >= 0; %% 没有直线约束结果更好些
cvx_end


sol = y0;errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[];
D_theta = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew = T_se*(eye(4)-tem1);
% D_theta = ([sol(1) sol(5) sol(9) sol(13) sol(17) sol(21)]);
% D_d = [sol(2) sol(6) sol(10) sol(14) sol(18) sol(22)];
% D_a = [sol(3) sol(7) sol(11) sol(15) sol(19) sol(23)];
% D_alpha = ([sol(4) sol(8) sol(12) sol(16) sol(20) sol(24)]);

%  最小二乘法
[X, flag] = lsqr(Mi_set, Dset); 
X0 =zeros(36,1);
% 定义模型函数
% model = @(X) Mi_set * X-Dset; % 忽略独立变量，因为问题是直接线性求解
% options = optimoptions('lsqnonlin', 'Algorithm', 'levenberg-marquardt', 'Display', 'iter');
% [X, resnorm] = lsqnonlin(model, X0, [], [], options);


% 定义模型函数
% model = @(X, ~) Mi_set * X; % 忽略独立变量，因为问题是直接线性求解
% % 使用 lsqcurvefit
% options = optimoptions('lsqcurvefit', 'Display', 'iter');
% X = lsqcurvefit(model, X0, [],Dset, [], [], options);


sol = X;errors =[];errors_min =[]; min_p = []; min_b =[]; means_pro =[]; means_ben =[];
D_theta2 = ([sol(7) sol(11) sol(15) sol(19) sol(23) sol(27)]);
D_d2 = [sol(8) sol(12) sol(16) sol(20) sol(24) sol(28)];
D_a2 = [sol(9) sol(13) sol(17) sol(21) sol(25) sol(29)];
D_alpha2 = ([sol(10) sol(14) sol(18) sol(22) sol(26) sol(30)]);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_partnew2 = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(34:36)); tem1(1:3,4) = sol(31:33);
Trans_senew2 = T_se*(eye(4)-tem1);







fileDir = 'D:\个人资料\小论文\参数辨识\calibration\calibration\';
origin_point = load('D:\个人资料\小论文\参数辨识\calibration\calibration\Hexagon.txt');
for ii = 1:Num_p
    figure(ii)
    fileName = [fileDir, num2str(ii), '.txt'];
    scan_point = load(fileName);
    T_s = forwardkinematicnew((angles(ii,:)),D_theta,D_d,D_a,D_alpha,6);
    Ai = forwardkinematicnew((angles(ii,:)),D_theta2,D_d2,D_a2,D_alpha2,6);
    MP = [scan_point ones(size(scan_point,1),1)]';
    MPw = Trans_partnew*T_s*Trans_senew*MP;
    MPo = Trans_partnew2*Ai*Trans_senew2*MP;
    % MPo = T_part*Ai*T_se*MP;
    scatter3(origin_point(:,1),origin_point(:,2),origin_point(:,3),'.r');hold on;axis equal
    scatter3(MPw(1,:),MPw(2,:),MPw(3,:),'.g');hold on;axis equal
    scatter3(MPo(1,:),MPo(2,:),MPo(3,:),'.y');hold on;axis equal
    % D = pdist2(origin_point, MPw(1:3,:)');
    distances = sum((origin_point-MPw(1:3,:)').^2,2).^0.5;
    % [distances, idx] = min(D, [], 2); % 对每一行找最小值的索引
    % D2 = pdist2(origin_point, MPo(1:3,:)');
    distances2 = sum((origin_point-MPo(1:3,:)').^2,2).^0.5;
    % [distances2, idx2] = min(D2, [], 2); % 对每一行找最小值的索引
    % disp('mean_ours:')
    mean_ours = mean(distances);
    % disp('mean_old:')
    mean_old = mean(distances2);
    errors = [errors;mean_old - mean_ours];
    min_ours = min(distances);
    % disp('mean_old:')
    min_old = min(distances2);
    errors_min = [errors_min;min_old - min_ours];
    min_p = [min_p;min_ours];
    min_b = [min_b;min_old];
    means_pro =[means_pro;mean_ours];
    means_ben =[means_ben;mean_old];
    nearest_points = [scan_point, origin_point(idx, :), distances]; % 将 P 和对应的最近点 Q 拼接
    view(-27,18)
end

min_p(15)=[]; %% 第十五组数据存在误差
min_b(15)=[];
min_p(18)=[]; %% 第十五组数据存在误差
min_b(18)=[];
figure(Num_p+1)
plot(1:Num_p-2,min_p,'.g','MarkerSize', 20);hold on
scatter(1:Num_p-2,min_p,'black')
title('最小值误差');
plot(1:Num_p-2,min_p,'-.k','LineWidth', 1);hold on
plot(0:Num_p-2,zeros(Num_p-1),'r','LineWidth', 2)
plot(1:Num_p-2,min_b,'.r','MarkerSize', 20);hold on
scatter(1:Num_p-2,min_b,'black')
plot(1:Num_p-2,min_b,'y','LineWidth', 1);hold on

means_pro(15)=[];means_ben(15)=[];
means_pro(18)=[];means_ben(18)=[];
figure(Num_p+2)
plot(1:Num_p-2,means_pro,'.g','MarkerSize', 20);hold on
scatter(1:Num_p-2,means_pro,'black')
title('均值误差');
plot(1:Num_p-2,means_pro,'-.k','LineWidth', 1);hold on
plot(0:Num_p-2,zeros(Num_p-1),'r','LineWidth', 2)
plot(1:Num_p-2,means_ben,'.r','MarkerSize', 20);hold on
scatter(1:Num_p-2,means_ben,'black')
plot(1:Num_p-2,means_ben,'y','LineWidth', 1);hold on











H = Mi_set'*Mi_set;
f = (Dset'*Mi_set)';
A = [];
b = [];
lb =  -0.0154*ones(36,1);%
ub = 0.0075*ones(36,1);
% lb=[];ub=[];
%             minimize     0.5*x'*H*x+f'*x
%             subject to         A*x          <= b
%                                B*x           = c
%                             l <= x <= u
% [x,fval,exitflag,output,lambda]=quadprog(H,f,A,b,B,c,l,u,x0,options)
%
try
    [x,fval,exitflag,output,lambda] = quadprog(H,f,A,b,[],[],lb,ub,Y);
catch ME
    disp( 'Error with mosek toolbox, use built-in quadprog instead. ');
    opts = optimoptions('quadprog','Display','on');
    [x,fval,exitflag,output,lambda] = quadprog(H,f,A,b,[],[],lb,ub,Y,opts);
end


cvx_begin SDP
variable y0(36)
variable u
minimize ((Mi_set*y0-Dset)'*(Mi_set*y0-Dset)+y0'*y0);

cvx_solver SDPT3; %SeDuMi  SDPT3
subject to
% (ML_set*y0-DLset)'*(ML_set*y0-DLset)<u;
cvx_end

%% ----------点约束----------------------
n_beta = 36;
[Q2, R2]=qr(Mi_set);
Q21 = Q2(:,1:36);
Q22 = Q2(:,37:end);
R1 = R2(1:36,:);
rho1 = Q21'*(Dset);
rho2 = Q22'*(Dset);
% rho2_norm_sqr_wls2 = norm(rho2);
rho2_norm_sqr_wls = norm(rho2)^2;
cvx_begin SDP
variable y0(36)
variable u
minimize max((Mi_set*y0-Dset)'*(Mi_set*y0-Dset));

cvx_solver SDPT3; %SeDuMi  SDPT3
% subject to
% U2 = [u - rho2_norm_sqr_wls,   (R1*y0 - rho1)';...
%  R1*y0 - rho1, eye(n_beta)];
% U2>=0;
% U2=(ML_set*y0-DLset)'*(ML_set*y0-DLset);
% U2<u;
% u>0;
cvx_end

%% ----------------------------------------


% 直线
[Q1, R11]=qr(ML_set);
Q11 = Q1(:,1:36);
Q12 = Q1(:,37:end);
R1 = R11(1:36,:);
rho1 = Q11'*(DLset);
rho2 = Q12'*(DLset);
rho2_norm_sqr_wls21 = norm(rho12)^2;
save ./tmp_Data/calibInput.mat rho1 rho2 R1
% ------------------------------
cvx_begin SDP
% cvx_solver SDPT3; %SeDuMi  % 閫夋嫨姹傝В鍣? SDPT3
variable u0
variable y0(36)

U2 = [u0 - rho2_norm_sqr_wls21,   (R11*y0 - rho11)';...
    R11*y0 - rho11, eye(n_beta)];
subject to
% U1>0;
U2>=0;
cvx_end


%% -------------line-------------------
[u1,w,v]=svd(ML_set);
% A1 = 2* DLset' * (u1*w*v');
% A11 = D_matrix'*D_matrix;
% A11 = (norm(u1'*DLset))^2;
A1 = u1'*DLset;
% B1 = w(1:36,:);
B1 = w(1:36,:)*v';
A11 = A1(1:36,:);
A12 = A1(37:end,:);
cvx_begin SDP
% cvx_solver SDPT3; %SeDuMi  % 閫夋嫨姹傝В鍣? SDPT3
variable u0
variable y0(36)
minimize max((ML_set*y0-DLset)'*(ML_set*y0-DLset)+y0'*y0);
U_rho = [u0 -norm(A12)^2,   (A11+B1*y0)';...
    A11+B1*y0, eye(n_beta);];
subject to
U_rho>=0;
cvx_end
%% ---------------------------------




cvx_begin SDP
variable y0(36)
variable u
minimize max((ML_set*y0-DLset)'*(ML_set*y0-DLset)+y0'*y0);

cvx_solver SDPT3; %SeDuMi  SDPT3
subject to
% y0 >=  min(Y);
% y0 <= max(Y);
cvx_end