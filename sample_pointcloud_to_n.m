function ptCloud_sampled = sample_pointcloud_to_n(ptCloud, targetNum)
    % 自动调整体素大小，采样到目标数量
    numPoints = ptCloud.Count;
    bbox = max(ptCloud.Location) - min(ptCloud.Location);
    gridSize = norm(bbox) / 50;  % 初始体素大小

    for i = 1:20  % 最多尝试 20 次
        ptCloud_ds = pcdownsample(ptCloud, 'gridAverage', gridSize);
        count = ptCloud_ds.Count;
        if abs(count - targetNum) < 50
            break;
        end
        scale = sqrt(count / targetNum);
        gridSize = gridSize * scale;
    end

    ptCloud_sampled = ptCloud_ds;
end
