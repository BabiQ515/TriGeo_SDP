function simulate_pose(angleset,A,B,Pc_set,Q_set,D_theta0, D_d0, D_alpha0, D_a0,filename1,x)
Num_p = size(angleset);  % 采集点云数量
ind=[];
 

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
Delta_D = []; M_matrixi =[];  Dset =[]; Mi_set =[];condi=[]; condi2 =[];
 
 ind = [ ];
indx =0;
T_se = A  ;
T_part = B ;
indx =0;
for j = 1:Num_p
    indx = indx + 1;
    M_matrixi =[];Delta_D =[];
    a = find(j==ind);
    if isempty(a)
    angle_s = angleset(j,:);
    p_s = Pc_set{1,j}; % 扫描点云数据{s}
    q_s = Q_set{1,j}; % 数模点云{world}
    PS = [p_s ones(size(q_s,1),1)]';
    %% 接下来对采集点云进行参数辨识
 
        tic
        J = CalJacobian_dh_fast(angle_s, D_theta0, D_d0, D_a0, D_alpha0);
        toc
        numi = size(1:80:size(p_s,1),2);
    for i = 1:80:size(p_s,1)
        %% --------第j组测点------------------
        Ai =  zhengyundongxue((angle_s),6);
        try
             Mpw = T_part*Ai*T_se*PS(:,i); %% 机器人位姿
        catch
            disp("1")
        end
        % 1--工件坐标系误差
        M1 = [T_part(1:3,1:3),skew(T_part(1:3,4)-Mpw(1:3))*T_part(1:3,1:3)];
        % 2--机器人误差
        T_we = T_part*Ai;
        M2 =[T_we(1:3,1:3), skew(T_we(1:3,4)-Mpw(1:3))*T_we(1:3,1:3)]*J;
        % 3--手眼位姿偏差
        T_sw = T_part*Ai*T_se;
        M3 = [T_sw(1:3,1:3), skew(T_sw(1:3,4)-Mpw(1:3))*T_sw(1:3,1:3)];
        Gs = [M1 M2 M3];
        A_ijj = Mpw(1:3)- q_s(i,1:3)'; % ΔDi
        if ~isempty(Delta_D)
            Delta_D = Delta_D+ A_ijj;
            M_matrixi= M_matrixi+Gs; % Dset = [Dset;A_ijj];Mi_set =[Mi_set;Gs];
        else
            Delta_D =  A_ijj;
            M_matrixi= Gs;  %Dset = A_ijj;Mi_set =Gs;
        end        
    end
        Mi_set = [Mi_set;M_matrixi/numi]; Dset = [Dset;Delta_D/numi];
        condi{indx} = Delta_D;  condi2{indx} = M_matrixi;
    end
    
end



%% run solver_zwz
 % save('data_result_simulate.mat', 'Mi_set', 'Dset');
 % save(filename1, 'Mi_set', 'Dset');

 switch x
     case '0.01'
         save('data_result_simulate_0.01new.mat', 'Mi_set', 'Dset');
     case '0.02'
         save('data_result_simulate_0.02new.mat', 'Mi_set', 'Dset');
     case '0.04'
         save('data_result_simulate_0.04new.mat', 'Mi_set', 'Dset');
     case '0.06'
         save('data_result_simulate_0.06new.mat', 'Mi_set', 'Dset');
     case '0.08'
         save('data_result_simulate_0.08new.mat', 'Mi_set', 'Dset');
    case '0.1'
         save('data_result_simulate_0.1new.mat', 'Mi_set', 'Dset');
     case '0.12'
         save('data_result_simulate_0.12new.mat', 'Mi_set', 'Dset');
     case '0.03'
         save('data_result_simulate_0.03new.mat', 'Mi_set', 'Dset');
    case '0.05'
         save('data_result_simulate_0.05new.mat', 'Mi_set', 'Dset');

    case '0.07'
         save('data_result_simulate_0.07new.mat', 'Mi_set', 'Dset');
     case '0.09'
         save('data_result_simulate_0.09new.mat', 'Mi_set', 'Dset');

     case '0.13'
         save('data_result_simulate_0.13new.mat', 'Mi_set', 'Dset');
     case '0.14'
         save('data_result_simulate_0.14new.mat', 'Mi_set', 'Dset');
     case '0.15'
         save('data_result_simulate_0.15new.mat', 'Mi_set', 'Dset');
     case '0.16'
         save('data_result_simulate_0.16new.mat', 'Mi_set', 'Dset');
     case '0.17'
         save('data_result_simulate_0.17new.mat', 'Mi_set', 'Dset');
     case '0.18'
         save('data_result_simulate_0.18new.mat', 'Mi_set', 'Dset');
     case '0.19'
         save('data_result_simulate_0.19new.mat', 'Mi_set', 'Dset');
     case '0.2'
         save('data_result_simulate_0.2new.mat', 'Mi_set', 'Dset');
      case '0.22'
         save('data_result_simulate_0.22new.mat', 'Mi_set', 'Dset');

 end