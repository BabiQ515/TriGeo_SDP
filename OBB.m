function obb_center = OBB(points)
%% 计算点主轴
% 1. 计算 OBB (PCA 确定主轴方向)
[coeff, score, ~] = pca(points); % coeff 是主轴方向

% 将点云投影到主轴上
projected = points * coeff;

% 获取主轴方向上的范围
min_proj = min(projected);
max_proj = max(projected);

% 包围盒 8 个顶点在主轴空间中的坐标
obb_vertices_proj = [
    min_proj(1), min_proj(2), min_proj(3);
    min_proj(1), min_proj(2), max_proj(3);
    min_proj(1), max_proj(2), min_proj(3);
    min_proj(1), max_proj(2), max_proj(3);
    max_proj(1), min_proj(2), min_proj(3);
    max_proj(1), min_proj(2), max_proj(3);
    max_proj(1), max_proj(2), min_proj(3);
    max_proj(1), max_proj(2), max_proj(3);
];

% 将顶点从主轴空间转换回原始空间
obb_vertices = obb_vertices_proj * coeff';

% 2. 计算中心点 (顶点的平均值)
obb_center = mean(obb_vertices);
% 
% % 3. 可视化点云和 OBB
% figure;
% hold on;
% pcshow(points, 'MarkerSize', 50); % 绘制点云
% 
% % 绘制 OBB 的顶点
% plot3(obb_vertices(:,1), obb_vertices(:,2), obb_vertices(:,3), 'ro', 'MarkerSize', 10);
% 
% % 绘制 OBB 的边
% obb_edges = [
%     1 2; 1 3; 1 5; 2 4; 2 6; 3 4; 3 7; 4 8; 
%     5 6; 5 7; 6 8; 7 8
% ];
% for i = 1:size(obb_edges, 1)
%     v1 = obb_vertices(obb_edges(i, 1), :);
%     v2 = obb_vertices(obb_edges(i, 2), :);
%     plot3([v1(1), v2(1)], [v1(2), v2(2)], [v1(3), v2(3)], 'g-');
% end
% 
% % 绘制中心点
% plot3(obb_center(1), obb_center(2), obb_center(3), 'b*', 'MarkerSize', 15);
% 
% title('点云及其 OBB 包围盒');
% xlabel('X'); ylabel('Y'); zlabel('Z');
% axis equal;
% grid on;
end