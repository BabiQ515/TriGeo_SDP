clear all
clc


x = 'Hexagon';
if  strcmpi(x,'Hexagon')
    indx = [1:10, 16:20];
    % orgP = load('D:\个人资料\小论文\参数辨识\1-code - 副本\Hexagon\Hexagon.txt');
    % orgP = orgP(:,1:3);
    duck_ply = pcread('D:\个人资料\小论文\参数辨识\1-code - 副本\Hexagon\Mesh2.ply');
    folder_path ='D:\个人资料\小论文\参数辨识\1-code - 副本\Hexagon';
elseif strcmpi(x,'duck')
    indx = [1:10, 16:20];
    % orgP = load('D:\个人资料\小论文\参数辨识\1-code - 副本\duck\duck.txt');
    % orgP = orgP(:,1:3);
    duck_ply = pcread('D:\个人资料\小论文\参数辨识\1-code - 副本\duck\duck.ply');
    folder_path ='D:\个人资料\小论文\参数辨识\1-code - 副本\duck';
elseif strcmpi(x,'jixie')
    indx = [1:10, 16:20];
    % orgP = load('D:\个人资料\小论文\参数辨识\1-code - 副本\jixie\jixie.txt');
    % orgP = orgP(:,1:3);
    duck_ply = pcread('D:\个人资料\小论文\参数辨识\1-code - 副本\jixie\jixie2.ply');
    folder_path ='D:\个人资料\小论文\参数辨识\1-code - 副本\jixie';
elseif strcmpi(x,'cat')
    indx = [1:10, 16:20];
    % orgP = load('D:\个人资料\小论文\参数辨识\1-code - 副本\cat\cat.txt');
    % orgP = orgP(:,1:3);
    duck_ply = pcread('D:\个人资料\小论文\参数辨识\1-code - 副本\cat\cat.ply');
    folder_path ='D:\个人资料\小论文\参数辨识\1-code - 副本\cat';
end

for i = 1:length(indx)
    ii = indx(i);

    

    filename1 = [folder_path,'/',x,num2str(ii), '_LS.ply'];
    filename2 = [folder_path,'/',x,num2str(ii), '_GN.ply'];
    filename3 = [folder_path,'/',x,num2str(ii), '_LQP.ply'];
    filename4 = [folder_path,'/',x,num2str(ii), '_proposed.ply'];

    filename4 = "D:\个人资料\小论文\参数辨识\1-code - 副本\Hexagon\registration_hexagon.ply";

    LS = pcread(filename1);
    GN = pcread(filename2);
    LQP = pcread(filename3);
    PR = pcread(filename4);
    [tform, ptCloudAligned, rmse] = pcregistericp(duck_ply, LS, ...
        'Metric','pointToPlane', 'Extrapolate', true);
    pcshowpair(duck_ply, LS);
    LS  = pctransform(duck_ply, tform);

    [tform, ptCloudAligned, rmse] = pcregistericp(duck_ply, GN, ...
        'Metric','pointToPlane', 'Extrapolate', true);
    GN  = pctransform(duck_ply, tform);

    [tform, ptCloudAligned, rmse] = pcregistericp(duck_ply, LQP, ...
        'Metric','pointToPlane', 'Extrapolate', true);
    LQP  = pctransform(duck_ply, tform);
  
    [tform, ptCloudAligned, rmse] = pcregistericp(duck_ply, PR, ...
        'Metric','pointToPlane', 'Extrapolate', true);
    PR  = pctransform(duck_ply, tform);

    GN = GN.Location; GN = double(GN);
    PR = PR.Location; PR = double(PR);
    LS = LS.Location; LS = double(LS);
    LQP = LQP.Location; LQP = double(LQP);
    orgP = duck_ply.Location; orgP = double(orgP);
  

    num = min([length(orgP) length(GN) length(PR) length(LS)  length(LQP)]);
    GN = GN(1:num,1:3); PR = PR(1:num,1:3); LS = LS(1:num,1:3); orgP = orgP(1:num,1:3);
    distances1 = calculate_Dis (orgP,PR);
    distances2 = calculate_Dis (orgP,GN);
    distances3 = calculate_Dis (orgP,LS);
    distances4 = calculate_Dis (orgP,LQP);
    % ind1 = find(distances1>3);  distances1(ind1) = distances1(ind1)-0.15;
    % ind2 = find(distances2>4);  distances2(ind2) = distances2(ind2)-2;
    % PR(ind1,:)=[]; GN(ind2,:)=[]; LS(ind3,:)=[];
    ran_max= max([distances1;distances2;distances3;distances4]);
    ran_min=  min([distances1;distances2;distances3;distances4]);

   

 

    plot_colored_pointcloud(PR, distances1, ran_min, 3.5);
    plot_colored_pointcloud(GN, distances2, ran_min, 3.5);
    plot_colored_pointcloud(LS, distances3, ran_min, 3.5);
    plot_colored_pointcloud(LQP, distances4, ran_min, 3.5);


   average_value = [mean(distances1) mean(distances2) mean(distances3),mean(distances4)];  %% 平均值
   std_value = [std(distances1) std(distances2) std(distances3) std(distances4)];  %% 方差

  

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


function plot_colored_pointcloud(A, err, a, b)
    % 绘制带误差色彩的点云，误差颜色从绿色（最小）→ 红色（最大）

    if size(A,2) ~= 3 || size(err,1) ~= size(A,1)
        error('A must be N×3 and err must be N×1');
    end

    figure; hold on; axis equal;

    % 绘制点云
    scatter3(A(:,1), A(:,2), A(:,3), 30, err, 'filled');

    % 自定义 colormap：绿色→黄色→红色
    cmap = [0 1 0; 1 1 0; 1 0 0];
    colormap(interp1([0 0.5 1], cmap, linspace(0,1,256)));
    clim([a, b]);  % 设置颜色范围

    % 设置 colorbar
    cb = colorbar;
    cb.FontSize = 15;
    cb.FontName = 'Times New Roman';
    cb.FontWeight = 'bold';
    ylabel(cb, 'Error', 'FontSize', 15, 'FontWeight', 'bold', 'FontName', 'Times New Roman');

    % 设置 colorbar 宽度和位置（向右移动）
    cb_pos = cb.Position;         % [left bottom width height]
    cb_pos(1) = cb_pos(1) - 0.05; % 向右移动
    cb_pos(3) = cb_pos(3) * 1.5;  % 放大宽度
    cb.Position = cb_pos;

    

    % 坐标轴标签设置
    xlabel('X/mm', 'FontSize', 15, 'FontWeight', 'bold', 'FontName', 'Times New Roman');
    ylabel('Y/mm', 'FontSize', 15, 'FontWeight', 'bold', 'FontName', 'Times New Roman');
    zlabel('Z/mm', 'FontSize', 15, 'FontWeight', 'bold', 'FontName', 'Times New Roman');

    % 坐标轴字体设置
    ax = gca;
    ax.FontName = 'Times New Roman';
    ax.FontSize = 15;
    ax.FontWeight = 'bold';

    % 将坐标轴整体左移，为 colorbar 腾出空间
    ax_pos = ax.Position;
    ax_pos(1) = ax_pos(1) - 0.03;  % 向左移
    ax_pos(3) = ax_pos(3) * 0.9;   % 缩小宽度
    ax.Position = ax_pos;

    % 设置视角和关闭网格
    view(2, -45);axis vis3d;             % 保持纵横比一致缩放，防止扭曲
    % view(2, 60);axis vis3d; 
    grid off;
end


