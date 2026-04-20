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
Delta_D = []; M_matrixi =[];  Dset =[]; Mi_set =[];
for j = 1:Num_p
    angle_s = angleset(j,:);
    p_s = Pc_set{1,j}; % 扫描点云数据{s}
    q_s = Q_set{1,j}; % 数模点云{world}
    PS = [p_s ones(size(q_s,1),1)]';
    %% 接下来对采集点云进行参数辨识
    % load diffT_J.mat
    for i = 1:10:size(p_s,1)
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
        J = TestJacobian(angle_s);
        % toc
        % J=AugJacobiaerror((angle_s));
        
        R_B_E = Ai(1:3, 1:3);
       % 构建转换矩阵
       TransformationMatrix = blkdiag(R_B_E, R_B_E);
       %TransformationMatrix(1:3,4:6) = -[cross(R_B_E(:,1),Ai(1:3,4)) cross(R_B_E(:,2),Ai(1:3,4)) cross(R_B_E(:,3),Ai(1:3,4))]';
        Mpb = Ai*T_se*PS(:,i);Mpe = T_se*PS(:,i);
        adv = zeros(6,6);
        adv(1:3,1:3) = Ai(1:3,1:3); adv(4:6,4:6) = Ai(1:3,1:3);
        tem = kron(Mpe',T_part);
        T_we = T_part*Ai;
        M2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-Mpw(1:3))*T_we(1:3,1:3)]*TransformationMatrix*J;
        T_sw = T_part*Ai*T_se;
        M3 = [T_sw(1:3,1:3), skew2(T_sw(1:3,4)-Mpw(1:3))*T_sw(1:3,1:3)];
        Gs = [M1 M2 M3];
        % Gs = [M1 M3];
        A_ijj = Mpw(1:3)- q_s(i,1:3)'; % ΔDi

        if ~isempty(Delta_D)
            Delta_D = Delta_D+ A_ijj;
            M_matrixi= M_matrixi+Gs; Dset = [Dset;A_ijj];Mi_set =[Mi_set;Gs];
        else
            Delta_D =  A_ijj;
            M_matrixi= Gs;  Dset = A_ijj;Mi_set =Gs;
        end
    end
    % Dset = [Dset;Delta_D/size(p_s,1)'];
    % Mi_set = [Mi_set;M_matrixi/size(p_s,1)];
end
%% -------------------------------------------