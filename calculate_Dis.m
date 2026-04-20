function distances = calculate_Dis (A,B)
% 假设 A 和 B 是 Nx3 和 Mx3 点云矩阵
k = 6;  % 邻域点数量

% 构建 KDTree for A
Mdl = KDTreeSearcher(A);

distances = zeros(size(B, 1), 1);  % 保存点到平面距离

for i = 1:size(B, 1)
    % 对于B中第i个点，找到A中最近的一个点
    [idx, ~] = knnsearch(Mdl, B(i,:), 'K', k);

    % 邻域点
    neighbors = A(idx, :);

    % 平面拟合：PCA方法，主方向是法向量
    mu = mean(neighbors, 1);
    C = bsxfun(@minus, neighbors, mu);
    [~, ~, V] = svd(C, 'econ');
    normal = V(:, end);  % 法向量是主成分中最小的一个

    % 计算点到平面的距离
    d = dot(B(i,:) - mu, normal);
    distances(i) = abs(d);  % 距离取绝对值
end

% % 可视化或统计距离结果
% mean_dist = mean(distances);
% fprintf('平均点到平面距离为: %.4f\n', mean_dist);

 