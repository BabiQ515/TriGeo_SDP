 

clear; clc;

folders = {'simulate_0.01', 'simulate_0.02', 'simulate_0.03', 'simulate_0.04', 'simulate_0.05', 'simulate_0.06', ...
    'simulate_0.07', 'simulate_0.08', 'simulate_0.09', 'simulate_0.1', 'simulate_0.11', 'simulate_0.12', ...
    'simulate_0.13', 'simulate_0.14', 'simulate_0.15', 'simulate_0.16', 'simulate_0.17', 'simulate_0.18', ...
    'simulate_0.19', 'simulate_0.2'};

pose_err = [];
vec_err = [];

for i = 1:length(folders)
    file_path = fullfile(folders{i}, 'pose.mat');
    if isfile(file_path)
        load(file_path);
        pose_err = [pose_err; pose.poserr];
        vec_err = [vec_err; pose.vecerr];
    else
        fprintf('文件不存在: %s\n', file_path);
    end
end

filename1 = 'pose_error_simulate_zoom.fig';
drawing_with_inset(pose_err, filename1);

filename2 = 'vec_error_simulate.fig';
drawing_original(vec_err, filename2);

d1 = mean(pose_err, 1);
d2 = mean(vec_err, 1);

rate1 = (d1(1) - d1(2:end)) ./ d1(2:end) * 100
rate2 = (d2(1) - d2(2:end)) ./ d2(2:end) * 100


function drawing_with_inset(data, filename)
noise_levels = [0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.1, ...
    0.11, 0.12, 0.13, 0.14, 0.15, 0.16, 0.17, 0.18, 0.19, 0.2];

fig1 = figure('Color', 'white', 'Position', [100, 100, 760, 430]);

plot(noise_levels, data(:,1), '-o', 'LineWidth', 1.8, 'MarkerSize', 6, ...
    'Color', [0.12, 0.47, 0.71], 'DisplayName', 'Proposed Method');
hold on;
plot(noise_levels, data(:,2), '-s', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [1.00, 0.50, 0.00], 'DisplayName', 'LS Method');
plot(noise_levels, data(:,3), '-^', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0.18, 0.63, 0.18], 'DisplayName', 'GN Method');
plot(noise_levels, data(:,4), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0.84, 0.15, 0.16], 'DisplayName', 'QP Method');
plot(noise_levels, data(:,5), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0, 0, 0], 'DisplayName', 'Uncalibration Method');

set(gca, 'FontName', 'Times New Roman', 'FontSize', 16, 'Box', 'off', ...
    'TickDir', 'out', 'LineWidth', 1, 'FontWeight', 'bold');
xlabel('Noise Level \sigma', 'FontSize', 16, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
ylabel('e_t/mm', 'FontSize', 16, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 12, 'Box', 'off');

zoom_x = [noise_levels(1), noise_levels(end)];
col1_min = min(data(:,1));
col1_max = max(data(:,1));
y_margin = max(0.002, 0.05 * (col1_max - col1_min));
zoom_y = [col1_min - y_margin, col1_max + y_margin];

rectangle('Position', [zoom_x(1), zoom_y(1), zoom_x(2) - zoom_x(1), zoom_y(2) - zoom_y(1)], ...
    'EdgeColor', [0.12, 0.47, 0.71], 'LineStyle', '--', 'LineWidth', 1.2);

% ax_inset = axes('Position', [0.58, 0.22, 0.30, 0.28]);
% ax_inset = axes('Position', [0.58, 0.22, 0.30, 0.25]);
ax_inset = axes('Position', [0.43, 0.7, 0.26, 0.24]);
 % [左, 下, 宽, 高]


box on;
plot(ax_inset, noise_levels, data(:,1), '-o', 'LineWidth', 1.8, 'MarkerSize', 5, ...
    'Color', [0.12, 0.47, 0.71], 'MarkerFaceColor', [0.12, 0.47, 0.71]);
set(ax_inset, 'FontName', 'Times New Roman', 'FontSize', 11, 'LineWidth', 0.8, 'FontWeight', 'bold');
xlim(ax_inset, zoom_x);
ylim(ax_inset, zoom_y);
title(ax_inset, 'Zoom of Proposed Method', 'FontName', 'Times New Roman', 'FontSize', 11, 'FontWeight', 'bold');
xlabel(ax_inset, 'Noise Level \sigma', ...
    'FontName', 'Times New Roman', 'FontSize', 9, 'FontWeight', 'bold');
ylabel(ax_inset, 'e_t/mm', ...
    'FontName', 'Times New Roman', 'FontSize', 9, 'FontWeight', 'bold');

% 添加箭头，指向局部放大图
% annotation(fig1, 'textarrow', ...
%     [0.01, 0.079], ...
%     [0.55, 0.70], ...
%     'String', '', ...
%     'LineWidth', 1.2, ...
%     'Color', [0.12, 0.47, 0.71], ...
%     'HeadLength', 8, ...
%     'HeadWidth', 8);
% savefig(fig1, filename);
% print(fig1, '-dpng', '-r300', 'pose_error_simulate_zoom.png');
end


function drawing_original(data, filename)
noise_levels = [0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.1, ...
    0.11, 0.12, 0.13, 0.14, 0.15, 0.16, 0.17, 0.18, 0.19, 0.2];

fig1 = figure('Color', 'white', 'Position', [100, 100, 600, 400]);

plot(noise_levels, data(:,1), '-o', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0.12, 0.47, 0.71], 'DisplayName', 'Proposed Method');
hold on;
plot(noise_levels, data(:,2), '-s', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [1.00, 0.50, 0.00], 'DisplayName', 'LS Method');
plot(noise_levels, data(:,3), '-^', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0.18, 0.63, 0.18], 'DisplayName', 'GN Method');
plot(noise_levels, data(:,4), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0.84, 0.15, 0.16], 'DisplayName', 'QP Method');
plot(noise_levels, data(:,5), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, ...
    'Color', [0, 0, 0], 'DisplayName', 'Uncalibration Method');
hold off;

set(gca, 'FontName', 'Times New Roman', 'FontSize', 16, 'Box', 'off', ...
    'TickDir', 'out', 'LineWidth', 1, 'FontWeight', 'bold');
xlabel('Noise Level \sigma', 'FontSize', 16, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
ylabel('e_R/rad', 'FontSize', 16, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 12, 'Box', 'off');

savefig(fig1, filename);
print(fig1, '-dpng', '-r300', 'vec_error_simulate.png');
end
