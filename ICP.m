% fixed = load("D:\个人资料\小论文\参数辨识\calibration\calibration\jixie1\xiugai\source.txt");  % 目标点云
% folder_path = 'D:\个人资料\小论文\参数辨识\calibration\calibration\jixie1\xiugai\' ;
% fixed = pointCloud(fixed(:,1:3));
% visualize = 1;
% for i = 1:50
%     % 读取两个点云文件（源和目标）
%     filename = [folder_path, num2str(i),  '.txt'];
%     moving = load(filename); % 源点云（模拟变换后）
%     xyz = moving(:, 1:3);
%     rgb = uint8(moving(:, 4:6));  % RGB 必须为 uint8 类型
%     moving = pointCloud(xyz, 'Color', rgb);
%     moving =sample_pointcloud_to_n(moving, 2000);
%     % -------- 2. 粗配准：基于特征匹配 (FPFH + RANSAC) --------
% % 计算FPFH特征
% fixed_features  = extractFPFHFeatures(fixed);
% moving_features = extractFPFHFeatures(moving);
% 
% % 使用 RANSAC 匹配粗对齐
% [indexPairs, matchMetric] = matchFeatures(moving_features, fixed_features, 'Unique', true);
% matched_fixed  = fixed.Location(indexPairs(:,2), :);
% matched_moving = moving.Location(indexPairs(:,1), :);
% 
% % 初始变换估计
% tform_init = estimateGeometricTransform3D(matched_moving, matched_fixed, 'rigid');
% 
% % 粗配准结果
% pc_moving_init = pctransform(moving, tform_init);
% 
% % -------- 3. 精配准：ICP --------
% [tform_icp, aligned_pc, rmse] = pcregistericp(pc_moving_init, fixed, 'Metric','pointToPlane');
% 
% % -------- 4. 合并变换 --------
% tform_total = rigid3d(tform_icp.T * tform_init.T);
% 
% % -------- 5. 可视化 --------
% if visualize
%     figure(i);
%     subplot(1,3,1);
%     pcshowpair(pc_fixed, pc_moving);
%     title('原始点云');
%     subplot(1,3,2);
%     pcshowpair(pc_fixed, pc_moving_init);
%     title('粗配准后');
%     subplot(1,3,3);
%     pcshowpair(pc_fixed, aligned_pc);
%     title('精配准后');
% end
% 
% end
 



fixed = load("D:\个人资料\小论文\参数辨识\calibration\calibration\jixie1\xiugai\source.txt");  % 目标点云
folder_path = 'D:\个人资料\小论文\参数辨识\calibration\calibration\jixie1\xiugai\';
fixed = pointCloud(fixed(:,1:3));
fixed = pcdownsample(fixed, 'gridAverage', 0.005);  % 可选：降采样提高速度
visualize = 1;

for i = 1:50
    try
        % 读取源点云
        filename = [folder_path, num2str(i), '.txt'];
        moving = load(filename); 
        xyz = moving(:, 1:3);
        rgb = uint8(moving(:, 4:6));
        moving = pointCloud(xyz, 'Color', rgb);
        moving = sample_pointcloud_to_n(moving, 2000);

 

        % -------- 精配准：ICP（对原始高精度点云） --------
        [tform_icp, aligned_pc, rmse_icp] = pcregistericp(moving, ...
                                                          fixed, 'Metric','pointToPlane');

        % -------- 合并变换 --------
        tform_total = rigid3d(tform_icp.T * tform_init.T);

        % -------- 可视化 --------
        if visualize
            figure(i);
            % subplot(1,3,1); pcshowpair(fixed, moving);      title('原始点云');
             pcshowpair(fixed, aligned_pc);  title('精配准');
        end
    catch ME
        warning("帧 %d 出错：%s", i, ME.message);
        continue;
    end
end

