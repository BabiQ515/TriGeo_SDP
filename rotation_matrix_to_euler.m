function euler_angles = rotation_matrix_to_euler(R)
    % 输入：旋转矩阵 R
    % 输出：欧拉角 (单位：度)

    % 确保旋转矩阵是正交的
    assert(abs(det(R) - 1) < 1e-6, '旋转矩阵的行列式应为1');

    % 计算欧拉角
    sy = sqrt(R(1,1)^2 + R(2,1)^2);
    
    singular = sy < 1e-6; % 检查是否是奇异情况

    if ~singular
        x = atan2(R(3,2), R(3,3));
        y = atan2(-R(3,1), sy);
        z = atan2(R(2,1), R(1,1));
    else
        x = atan2(-R(2,3), R(2,2));
        y = atan2(-R(3,1), sy);
        z = 0;
    end

    % 将弧度转换为度
    euler_angles = rad2deg([x, y, z]);
end


