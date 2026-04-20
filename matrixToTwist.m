function xi = matrixToTwist(M)
    % 检查输入是否为4x4矩阵
    if ~isequal(size(M), [4, 4])
        error('输入矩阵必须为4x4');
    end
    
    % 提取旋转和位移部分
    R = M(1:3, 1:3); % 旋转部分
    p = M(1:3, 4);   % 平移部分
    
    % 使用反对称矩阵提取旋转向量
    omega = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)] / 2;
    
    % 拼接结果为6x1向量 [v; omega]
    xi = [p; omega];
end
