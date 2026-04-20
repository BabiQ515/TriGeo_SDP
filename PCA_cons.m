clear all;clc
%% -----------加载数据20241112日最新code效果很好需要添加直线和夹角约束-----------------------------

T_se = [ -0.998882  -0.0472516  0.00156487    -94.1248;
    -0.00324319   0.0354629   -0.999366    -25.8446;
    0.0471662   -0.998253  -0.0355765     166.451;
    0           0           0           1];

T_wb = [ -0.989675    0.143222 -0.00547605     105.081;
    -0.143257   -0.989663  0.00668603    -441.613;
    -0.00446185  0.00740148    0.999963     42.0814;
    0           0           0           1];

T_part = inv(T_wb);
folder = 'D:\个人资料\小论文\参数辨识\calibration\calibration';
addpath(folder);

load Joint_angle.mat
fileDir = 'D:\个人资料\小论文\参数辨识\calibration\calibration\';
origin_point = load('D:\个人资料\小论文\参数辨识\calibration\calibration\Hexagon.txt');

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

for i = 1:Num_p
    fileName = [fileDir, num2str(i), '.txt'];
    q = load('D:\个人资料\小论文\参数辨识\calibration\calibration\Hexagon.txt');
    p = load(fileName);
    Pc_set{1,i} = p;
    Q_set{1,i} = q;
    T_s = zhengyundongxue((angleset(i,:)),6);
    p_ci = [p ones(size(p,1),1)]';
    p_bi = T_part*T_s*T_se*p_ci;
    Pb_set{1,i} = p_bi;
end

T_seold = T_se; T_partold = T_part;
error_0 =[];

A_matrix = [];
D_matrix = [];
D_matrix_square = [];
M_matrix = [];
C_aft_matrix = [];
C_be_matrix = [];
A_plus_matrix = []; % 存放AxV的结果
M_plus_matrix = []; % 存放MxV的结果
angle_set = [];D = [];
%% ----------对应点对匹配----------------------
%% ---------先进行Tpart,Tse参数辨识与误差补偿
Delta_D = []; M_matrixi =[];  Dset =[]; Mi_set =[];step = 100;
for j = 1:Num_p
    angle_s = angleset(j,:);
    p_s = Pc_set{1,j}; % 扫描点云数据{s}
    q_s = Q_set{1,j}; % 数模点云{world}
    PS = [p_s ones(size(q_s,1),1)]';
    %% 接下来对采集点云进行参数辨识
    % load diffT_J.mat
    for i = 1:step:size(p_s,1)
        %% --------第j组测点------------------
        Ai =  zhengyundongxue((angle_s),6);
        Mpw = T_part*Ai*T_se*PS(:,i); %% 机器人位姿
        % 1--工件坐标系误差
        M1 = [T_part(1:3,1:3),skew(T_part(1:3,4)-Mpw(1:3))*T_part(1:3,1:3)];
        % 2--机器人误差
        % tic
        % J = calculate_J(angle_s);
        % toc
        % tic
        % J = TestJacobian(angle_s);
        % toc
        % J=AugJacobiaerror((angle_s));

        % R_B_E = Ai(1:3, 1:3);
        % 构建转换矩阵
        % TransformationMatrix = blkdiag(R_B_E, R_B_E);
        %TransformationMatrix(1:3,4:6) = -[cross(R_B_E(:,1),Ai(1:3,4)) cross(R_B_E(:,2),Ai(1:3,4)) cross(R_B_E(:,3),Ai(1:3,4))]';
        % Mpb = Ai*T_se*PS(:,i);Mpe = T_se*PS(:,i);
        % adv = zeros(6,6);
        % adv(1:3,1:3) = Ai(1:3,1:3); adv(4:6,4:6) = Ai(1:3,1:3);
        T_we = T_part*Ai;
        % M2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-Mpw(1:3))*T_we(1:3,1:3)]*J;
        T_sw = T_part*Ai*T_se;
        M3 = [T_sw(1:3,1:3), skew2(T_sw(1:3,4)-Mpw(1:3))*T_sw(1:3,1:3)];
        % Gs = [M1 M2 M3];
        Gs = [M1 M3];
        A_ijj = Mpw(1:3)- q_s(i,1:3)'; % ΔDi
        % if ~isempty(Delta_D)
        %     Delta_D = Delta_D + A_ijj;
        %     M_matrixi= M_matrixi+Gs;
        % 
        % else
        %     Delta_D =  A_ijj;
        %     M_matrixi= Gs;
        %     % Dset = A_ijj;Mi_set =Gs;
        % end
        Dset = [Dset;A_ijj];Mi_set =[Mi_set;Gs];
    end
    % Dset = [Dset;Delta_D/size(1:step:size(p_s,1),2)'];
    % Mi_set = [Mi_set;M_matrixi/size(1:step:size(p_s,1),2)];
    % Delta_D = [];M_matrixi=[];
end
%% -------------------------------------------
X = pinv(Mi_set) * Dset;

% [X, flag] = lsqr(Mi_set, Dset);


[Q2, R2]=qr(Mi_set);
Q21 = Q2(:,1:12);
Q22 = Q2(:,13:end);
R1 = R2(1:12,:);
rho1 = Q21'*(Dset);
rho2 = Q22'*(Dset);
rho2_norm_sqr_wls2 = norm(rho2)^2;
save ./tmp_Data/calibInput.mat rho1 rho2 R1 X
% load tmp_Data/solution.mat
% sol = beta(2:end);
n_beta = 12;
cvx_begin SDP
variable X(12)
variable u
minimize u;

cvx_solver SDPT3; %SeDuMi  SDPT3
subject to
u - rho2_norm_sqr_wls2-(R1*X - rho1)'*(R1*X - rho1)>=0;
cvx_end


% % 补偿 T_se, T_part
sol = X(1:end);
tem  = zeros(4,4); tem(1:3,1:3) = skew(sol(4:6)); tem(1:3,4) = sol(1:3);
Trans_part = T_part*(eye(4)-tem);
tem1  = zeros(4,4); tem1(1:3,1:3) = skew(sol(10:12)); tem1(1:3,4) = sol(7:9);
Trans_se = T_se*(eye(4)-tem1);

T_se = Trans_se;
T_part= Trans_part;


error_0 =[];
A_matrix = [];
D_matrix = [];
D_matrix_square = [];
M_matrix = [];
C_aft_matrix = [];
C_be_matrix = [];
A_plus_matrix = []; % 存放AxV的结果
M_plus_matrix = []; % 存放MxV的结果
angle_set = [];D = [];


Diset = [];
Mi_set = [];
for j = 1:Num_p
    if  j == 15
        continue
    end
    angle_s = angleset(j,:);
    p_s = Pc_set{1,j}; % 扫描点云数据{s}
    q_s = Q_set{1,j}; % 扫描点云数据{s}
    PS = [p_s ones(size(p_s,1),1)]';
    M_plus_matrix = []; D_matrix = [];
    angle_g = angleset(j,:);
    p_g = Pc_set{1,j}; % 扫描点云数据{s}
    % 加载点云数据
    % PG = [p_g ones(size(p_g,1),1)]';
    Ai =  zhengyundongxue(angle_s,6);


    QS = OBB(q_s); %% OBB中心
    VS = pca(q_s); %% 主轴夹角

    %
    Mpw = T_part*Ai*T_se*PS; %% 机器人位姿
    PS = OBB(Mpw(1:3,:)'); %% OBB中心
    % PS = [PS 1]';
    VA = pca(Mpw(1:3,:)'); %% 主轴夹角
    % 1--工件坐标系误差
    M1 = [T_part(1:3,1:3),skew(T_part(1:3,4)-PS(1:3)')*T_part(1:3,1:3)];
    % % 2--机器人误差
    J = TestJacobian(angle_s);
    T_we = T_part*Ai;
    M2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-PS(1:3)')*T_we(1:3,1:3)]*J;
    % 3--手眼误差
    T_sw = T_part*Ai*T_se;
    M3 = [T_sw(1:3,1:3), skew2(T_sw(1:3,4)-PS(1:3)')*T_sw(1:3,1:3)];
    Gs = [M1 M2 M3];

    M_ijj = Gs;
    delta_j = PS'-QS';

    Diset = [Diset;delta_j];
    Mi_set = [Mi_set;M_ijj];
    M_plus_matrix = []; D_matrix = [];
end
Dpset = Diset;
Mp_set = Mi_set;
save D:/个人资料/小论文/pcacons.mat Dpset Mp_set
[Y, flag] = lsqr(Mi_set, Diset);

function E = skew2(v)
E = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end