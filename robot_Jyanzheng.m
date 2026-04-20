sol = X;
D_theta = [sol(1) sol(5) sol(9) sol(13) sol(17) sol(21)];
D_d = [sol(2) sol(6) sol(10) sol(13) sol(18) sol(22)];
D_a = [sol(3) sol(7) sol(11) sol(15) sol(19) sol(23)];
D_alpha = [sol(4) sol(8) sol(12) sol(16) sol(20) sol(24)];

fileDir = 'D:\个人资料\小论文\参数辨识\calibration\calibration\';
origin_point = load('D:\个人资料\小论文\参数辨识\calibration\calibration\Hexagon.txt');
for ii = 1:30
    figure(ii)
    fileName = [fileDir, num2str(ii), '.txt'];
    scan_point = load(fileName);
    % origin_point = double(origin_point.Location);
    T_s = forwardkinematicnew((angles(ii,:)),D_theta,D_d,D_a,D_alpha,6);
    Ai =  zhengyundongxue((angle_s),6);
    MP = [scan_point ones(size(scan_point,1),1)]';
    MPw = T_part*T_s*T_se*MP;
    MPo = T_part*Ai*T_se*MP;
    
    % MPw = inv(T_wb)*T_s*T_es*MP;
    % 创建点云对象
    scatter3(origin_point(:,1),origin_point(:,2),origin_point(:,3),'.r');hold on;axis equal
    scatter3(MPw(1,:),MPw(2,:),MPw(3,:),'.g');hold on;axis equal
    % scatter3(MPo(1,:),MPo(2,:),MPo(3,:),'.y');hold on;axis equal
    % D = pdist2(origin_point, MPw(1:3,:)');
    [distances, idx] = min(D, [], 2); % 对每一行找最小值的索引
    % max(distances)
    % min(distances)
    mean(distances)
    % 输出最近点对
    nearest_points = [scan_point, origin_point(idx, :), distances]; % 将 P 和对应的最近点 Q 拼接
    view(0,90)
end
