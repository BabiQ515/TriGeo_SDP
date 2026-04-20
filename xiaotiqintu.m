% function xiaotiqintu(Name, DataL, filename)
%     % 输入：
%     % Name: 方法名称，如 {'AAA','BBB','CCC'}
%     % DataL: 每列一个方法数据
%     % filename: 保存图文件名
% 
%     fig1 = figure(32); clf; hold on;
% 
%     % 配色
%     CList = [153,153,253; 255,153,154] / 255;
% 
%     % 设置间隔倍数（越大越疏）
%     spacing = 2.5;
%     x_pos = spacing * (0:length(Name)-1) + 1;
% 
%     % 自适应宽度
%     minWidth = 0.25;
%     maxWidth = 0.5;
%     std_all = std(DataL, 0, 1);
%     std_norm = (std_all - min(std_all)) / (max(std_all) - min(std_all) + eps);
%     widths = minWidth + (maxWidth - minWidth) * std_norm;
% 
%     ax = gca;
%     ax.NextPlot = 'add';
%     ax.Box = 'on';
%     ax.XGrid = 'on';
%     ax.YGrid = 'on';
%     ax.FontName = 'TimesNewRoman';
%     ax.FontSize = 15;
%     ax.XTick = x_pos;
%     ax.XTickLabel = Name;
%     ax.XTickLabelRotation = 30;
%     ax.XLim = [min(x_pos)-1, max(x_pos)+1];
% 
%     for i = 1:length(Name)
%         xi = x_pos(i);
%         data = DataL(:, i);
%         [f, yi] = ksdensity(data);
% 
%         % 小提琴绘制
%         fill(ax, [xi - f * widths(i), fliplr(xi + f * widths(i))], ...
%             [yi, fliplr(yi)], ...
%             mean(CList, 1), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
% 
%         % 四分位线
%         q25 = quantile(data, 0.25);
%         q75 = quantile(data, 0.75);
%         plot(ax, [-1,1,nan,-1,1,nan,0,0]*0.05 + xi, ...
%             [q75,q75,nan,q25,q25,nan,q75,q25], ...
%             'k', 'LineWidth', 1);
% 
%         % 中位数
%         scatter(xi, median(data), 20, 'filled', 'CData', [0,0,0]);
%     end
% 
%     % 保存图形
%     savefig(fig1, filename);
% end




function xiaotiqintu(Name, DataL, filename,spacing)
    fig1 = figure(32); clf; hold on;

    % 配色方案
    CList = lines(length(Name));  % 每个方法一种颜色

    % 设置间隔倍数（越大越疏）
    % spacing = 4.0;
    x_pos = spacing * (0:length(Name)-1) + 1;

    % 宽度控制
    minWidth = 0.2;
    maxWidth = 0.3;
    std_all = std(DataL, 0, 1);
    std_norm = (std_all - min(std_all)) / (max(std_all) - min(std_all) + eps);
    widths = minWidth + (maxWidth - minWidth) * std_norm;

    ax = gca;
    ax.NextPlot = 'add';
    % ax.Box = 'on';
    ax.XGrid = 'on';
    ax.YGrid = 'on';
    ax.FontName = 'Times New Roman';
    ax.FontSize = 24;
    ax.XTick = x_pos;
    ax.XTickLabel = Name;
    ax.XTickLabelRotation = 10;
    ax.XLim = [min(x_pos)-spacing, max(x_pos)+spacing];
    % xlabel('Pose Index', 'FontSize', 12)
    ylabel('Error (mm)', 'FontSize', 24)
    ax.XAxis.FontWeight = 'bold';  % 只加粗 X 轴文字
   ax.YAxis.FontWeight = 'bold';  % 加粗 Y 轴文字
    for i = 1:length(Name)
        xi = x_pos(i);
        data = DataL(:, i);
        [f, yi] = ksdensity(data);

        % 小提琴绘制
        fill(ax, [xi - f * widths(i), fliplr(xi + f * widths(i))], ...
            [yi, fliplr(yi)], ...
            CList(i,:), 'EdgeColor', 'k', 'LineWidth', 0.5, 'FaceAlpha', 0.6);

        % 四分位线
        q25 = quantile(data, 0.25);
        q75 = quantile(data, 0.75);
        plot(ax, [-1,1,nan,-1,1,nan,0,0]*0.05 + xi, ...
            [q75,q75,nan,q25,q25,nan,q75,q25], ...
            'k', 'LineWidth', 1);

        % 中位数
        scatter(xi, median(data), 25, 'filled', 'MarkerFaceColor', [0 0 0]);
    end
    grid off

    % 保存图形
    savefig(fig1, filename);
end
