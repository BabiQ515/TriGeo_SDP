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

 initial_angles = [0	53.43702046429000	0	53.4370204642900];
  final_angles = [179.99, 0, -126.61];

% initial_angles = [-7.28349103776978	-6.87062968120928	109.750774676714];
% % 旋转后的欧拉角
% final_angles = [-175.99, -9.22, -70.19];
% 
% initial_angles = [7.53375555476911	6.59497508043058	90.3608071687442];
% 旋转后的欧拉角
% final_angles = [173.45, 7.58, -89.65];

% initial_angles = [-6.65188756578448	7.48361709476609	87.8989098732062];
% % 旋转后的欧拉角
% final_angles = [172.76 -6.92 -92.10];

% initial_angles = [-4.39006747571283	-6.69440975039406	117.603375459752];
% % 旋转后的欧拉角
% final_angles = [-176.1, -7.0, -62.38];



% initial_angles = [3.2179, 9.4731, 67.5402];
% % 旋转后的欧拉角
% final_angles = [170.02, -0.62, -112.14];

%% --------------------------------------------------
% 计算初始和最终的旋转矩阵
R_initial = euler_to_rotation_matrix(initial_angles);
R_final = euler_to_rotation_matrix(final_angles);


% 计算两者之间的旋转矩阵
R_relative = R_initial'* R_final; % 计算相对旋转矩阵
disp(R_relative);

euler = rad2deg(rotm2eul(R_relative, 'XYZ'))


% R_relative_M =eul2rotm(deg2rad([-180 0 -180]),'XYZ');
R_relative_M =eul2rotm(deg2rad([0 180 0]),'XYZ');
% cuculate_angle=rad2deg(rotm2eul(inv(R_initial')*R_relative_M,'XYZ'));
cuculate_angle=rad2deg(rotm2eul(R_initial*R_relative_M,'XYZ'));
last_WPR = [cuculate_angle(1) -cuculate_angle(2:3)]+ [0.1   0  0]
final_angles-last_WPR