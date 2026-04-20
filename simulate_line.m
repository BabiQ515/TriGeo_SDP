function simulate_line(angleset,A,B,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,filename2,x)
%% A 手眼 B 机器人-世界坐标系
Num_p = size(angleset,1);  % 采集点云数量
 
ind = [ ];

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
Delta_D = []; M_matrixi =[];

step = 250;
T_se = A  ;
T_part = B  ;
ML_set = []; DLset =[];
% 直线约束
Mlen_set = [];Dlen_set =[];
%% -----------直线夹角约束------------------------
% 第j个位姿下第i 和ii个点之间距离 和数模中对应点对比
for j = 1:Num_p-1
    a = find(j==ind);
    if isempty(a)
        angle_s = angleset(j,:);
 
        Js = CalJacobian_dh_fast(angle_s, D_theta0, D_d0, D_a0, D_alpha0);
 
        p_s = Pc_set{1,j}; % 扫描点云数据{s}
        q_s = Q_set{1,j}; %% 数模点云数据{s}
        PS = [p_s ones(size(p_s,1),1)]';

        for i = j+1:Num_p
            count = 0;
            b = find(i==ind);
            if isempty(b)
                angle_g = angleset(i,:);
     
                 Jg = CalJacobian_dh_fast(angle_g, D_theta0, D_d0, D_a0, D_alpha0);
     
                p_g = Pc_set{1,i}; % 扫描点云数据{s}
                q_g = Q_set{1,i}; %% 数模点云数据{s}
                Pg = [p_g ones(size(p_g,1),1)]';
                M_matrixi =[]; Delta_D =[];
                M_matrixi_L =[]; Delta_D_L =[];

                for ii = 1:step:size(p_s,1)-300
                    %%------------------第j个位姿直线----------------------------------------
                    count = count + 1;
                    Ai =  zhengyundongxue(angle_s,6);
                    Mpw = T_part*Ai*T_se*PS(:,ii); %% 机器人位姿
                    % 1--工件坐标系误差
                    M1 = [T_part(1:3,1:3),skew(T_part(1:3,4)-Mpw(1:3))*T_part(1:3,1:3)];
                    % % 2--机器人误差
                    T_we = T_part*Ai;
                    M2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-Mpw(1:3))*T_we(1:3,1:3)]*Js;
                    % 3--手眼误差
                    T_sw = T_part*Ai*T_se;
                    M3 = [T_sw(1:3,1:3), skew(T_sw(1:3,4)-Mpw(1:3))*T_sw(1:3,1:3)];
                    Gs = [M1 M2 M3];
                    %% ------后一个点--------
                    Aj = zhengyundongxue(angle_g,6);
                    Mpa = T_part*Aj*T_se*Pg(:,ii+100);
                    Ma1 = [T_part(1:3,1:3),skew(T_part(1:3,4)-Mpa(1:3))*T_part(1:3,1:3)];
                    T_we = T_part*Aj;
                    Ma2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-Mpa(1:3))*T_we(1:3,1:3)]*Jg;
                    T_sw = T_part*Aj*T_se;
                    Ma3 = [T_sw(1:3,1:3), skew(T_sw(1:3,4)-Mpa(1:3))*T_sw(1:3,1:3)];
                    Gg = [Ma1 Ma2 Ma3];
                    delta_j = Mpw(1:3,end)-Mpa(1:3,end); % 采集点中直线距离 i -ii
                    M_pre = Gs -Gg; %% i - ii
                    delta_ii= q_s(ii,:)-q_g(ii+100,:);  % 数模中直线距离
                    % D_pre = delta_j - delta_ii';
                    cros_QP = cross(delta_ii/norm(delta_ii),delta_j/norm(delta_j))'; % 距离叉乘
                    B_ =skew(delta_ii)*M_pre/norm(delta_ii)/norm(delta_j); % 这里叉乘不好计算，因此采用叉乘转乘法，将前一项进行skew计算B_*delta
                    %  B_*delta + cros_QP
                    % 进一步 B相当于M； -cros_QP相当于delta
                    if ~isempty(Delta_D)
                        Delta_D = Delta_D+ cros_QP;
                        M_matrixi= M_matrixi+B_; % Dset = [Dset;A_ijj];Mi_set =[Mi_set;Gs];
                    else
                        Delta_D =  cros_QP;
                        M_matrixi= B_;  %Dset = A_ijj;Mi_set =Gs;
                    end

                    %%  利用 M_aft   D_aft  M_pre   D_pre  计算两直线长度约束；
                    % norm(delta_ii' - delta_j)
                    if norm(delta_ii' - delta_j)<8
                        D_i = delta_ii' - delta_j;
                        delta_w = M_pre;
                    else
                        % disp("这个点是噪声！！！")
                        count = count - 1;
                    end

                    if ~isempty(Delta_D_L)
                        Delta_D_L = Delta_D_L + D_i;
                        M_matrixi_L= M_matrixi_L+delta_w; % Dset = [Dset;A_ijj];Mi_set =[Mi_set;Gs];
                    else
                        Delta_D_L =  D_i;
                        M_matrixi_L= delta_w;  %Dset = A_ijj;Mi_set =Gs;
                    end
                                        
                end
            end
            if count ~= 0
                ML_set = [ML_set;M_matrixi/count]; DLset = [DLset;Delta_D/count];
                Mlen_set = [Mlen_set;M_matrixi_L/count]; Dlen_set = [Dlen_set;Delta_D_L/count];
            end
        end
    end
end
%% -----------------------------------------------
% save('linecon_simulate.mat', 'ML_set', 'DLset');
% save(filename2, 'ML_set', 'DLset');

switch x
    case '0.01'
        save('linecon_simulate_0.01new.mat', 'ML_set', 'DLset'); %% 注意这是夹角约束
        save('anglecon_simulate_0.01new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.02'
        save('linecon_simulate_0.02new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.02new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.04'
        save('linecon_simulate_0.04new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.04new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.06'
        save('linecon_simulate_0.06new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.06new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.08'
        save('linecon_simulate_0.08new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.08new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.1'
        save('linecon_simulate_0.1new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.1new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束

    case '0.12'
        save('linecon_simulate_0.12new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.12new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.03'
        save('linecon_simulate_0.03new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.03new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
   case '0.05'
        save('linecon_simulate_0.05new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.05new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约
    case '0.07'
        save('linecon_simulate_0.07new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.07new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.09'
        save('linecon_simulate_0.09new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.09new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.11'
        save('linecon_simulate_0.11new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.11new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.13'
        save('linecon_simulate_0.13new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.13new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.14'
        save('linecon_simulate_0.14new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.14new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.15'
        save('linecon_simulate_0.15new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.15new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.16'
        save('linecon_simulate_0.16new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.16new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.17'
        save('linecon_simulate_0.17new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.17new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.18'
        save('linecon_simulate_0.18new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.18new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.19'
        save('linecon_simulate_0.19new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.19new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
    case '0.2'
        save('linecon_simulate_0.2new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.2new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
   case '0.22'
        save('linecon_simulate_0.22new.mat', 'ML_set', 'DLset');%% 注意这是夹角约束
        save('anglecon_simulate_0.22new.mat', 'Mlen_set', 'Dlen_set'); %% 注意这是直线约束
end
