function euler_angles = rotation_matrix_to_euler(R)
    % 输入：旋转矩阵 R
    % 输出：欧拉角 (单位：度)

    % 确保旋转矩阵是正交的
    % assert(abs(det(R) - 1) < 1e-6, '旋转矩阵的行列式应为1');

    % 计算欧拉角
    sy = sqrt(R(1,1)^2 + R(2,1)^2);
    
    singular = sy < 1e-6; % 检查是否是奇异情况

    if ~singular
        x = atan2(R(3,2), R(3,3));  % 绕X轴
        y = atan2(-R(3,1), sy);      % 绕Y轴
        z = atan2(R(2,1), R(1,1));   % 绕Z轴
    else
        x = atan2(-R(2,3), R(2,2));  % 绕X轴
        y = atan2(-R(3,1), sy);      % 绕Y轴
        z = 0;                       % 绕Z轴
    end

    % 将弧度转换为度
    euler_angles = rad2deg([x, y, z]);
end

% 给定的旋转矩阵
R = [-0.335502702580459	-0.934412700926644	-0.119627926957643
0.928452012022920	-0.349476769859927	0.125868378470776
-0.159420192986331	-0.0688396083315891	0.984807753012208]
R(:,1)=-R(:,1); R(:,3)=-R(:,3);
% 将旋转矩阵转换为欧拉角
euler_angles = rotation_matrix_to_euler(R);
disp(euler_angles);

