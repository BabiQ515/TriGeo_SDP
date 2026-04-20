function R = euler_to_rotation_matrix(euler_angles)
    % 输入：欧拉角 (单位：度)
    % 输出：旋转矩阵 R

    % 将欧拉角转换为弧度
    phi = deg2rad(euler_angles(1)); % 绕X轴
    theta = deg2rad(euler_angles(2)); % 绕Y轴
    psi = deg2rad(euler_angles(3)); % 绕Z轴

    % 计算旋转矩阵
    R_x = [1, 0, 0;
           0, cos(phi), -sin(phi);
           0, sin(phi), cos(phi)];

    R_y = [cos(theta), 0, sin(theta);
           0, 1, 0;
           -sin(theta), 0, cos(theta)];

    R_z = [cos(psi), -sin(psi), 0;
           sin(psi), cos(psi), 0;
           0, 0, 1];

    % 总旋转矩阵
    R = R_z * R_y * R_x; % 矩阵乘法
end

% 给定的欧拉角
euler_angles = [179.99, 0, -126.6];

% 将欧拉角转换为旋转矩阵
R0 = euler_to_rotation_matrix(euler_angles);
disp(R0);
