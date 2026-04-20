clear all;clc
% x1 = 'simulate_0.1';
% x2 = 'simulate_0.2';
% x4 = 'simulate_0.4';
% x6 = 'simulate_0.6';
% x8 = 'simulate_0.8';
% x10 = 'simulate_0.1';
% x12 = 'simulate_0.12';

% 定义文件夹名称
% folders = {'simulate_0.01', 'simulate_0.02', 'simulate_0.04','simulate_0.06','simulate_0.08','simulate_0.1','simulate_0.12'};
folders = {'simulate_0.01', 'simulate_0.02', 'simulate_0.03','simulate_0.04','simulate_0.05','simulate_0.06',...
    'simulate_0.07','simulate_0.08','simulate_0.09','simulate_0.1','simulate_0.11','simulate_0.12','simulate_0.13','simulate_0.14','simulate_0.15',...
    'simulate_0.16','simulate_0.17','simulate_0.18','simulate_0.19' ,'simulate_0.2' };
pose_err = [];
vec_err = [];
% 循环加载每个文件夹中的 pse.mat 文件
for i = 1:length(folders)
    % 构造文件路径
    file_path = fullfile(folders{i}, 'pose.mat');
    
    % 检查文件是否存在
    if isfile(file_path)
        % 加载 mat 文件
        load(file_path);
        pose_err = [pose_err;pose.poserr];
        vec_err = [vec_err; pose.vecerr];
    else
        fprintf('文件不存在: %s\n', file_path);
    end
end
filename1 ='pose_error_simulate.fig';
drawing(pose_err,filename1)
filename2 ='vec_error_simulate.fig';
drawing(vec_err,filename2)

d1 = mean(pose_err,1);
d2 = mean(vec_err,1);


rate1 = (d1(1)-d1(2:end))./d1(2:end)*100
rate2 = (d2(1)-d2(2:end))./d2(2:end)*100


function drawing(data,filename)
% Define the data
noise_levels = [0.01, 0.02,0.03, 0.04, 0.05,0.06,0.07, 0.08, 0.09,0.1,0.11, 0.12,0.13,0.14,0.15,0.16,0.17,0.18,0.19,0.2];
% data = [
%     0.0880121374084229  0.102024595380427  0.0877180622598701  0.111191259966690;
%     0.213147432362906  0.668550370891924  0.606429404088411   1.51297533113003;
%     0.0975826568600092  0.188592563806282  0.160769161980653   0.104503020328639;
%     0.0890520094146358  0.276477064402193  0.310758290241751   0.256256646792753;
%     0.121660558865001   0.388531185217331  0.369840084852476   0.225976964562179;
%     0.0711403836125447  0.318535091842336  0.255819092881125   0.385154097655026;
%     0.122188397411064   0.496820379963396  0.454825573766504   0.554586092297868
% ];
% figure(2); 
% Create figure
fig1 = figure('Color', 'white', 'Position', [100, 100, 600, 400]);

% Plot lines for each method
plot(noise_levels, data(:,1), '-o', 'LineWidth', 1.5, 'MarkerSize', 6, 'Color', [0.12, 0.47, 0.71], 'DisplayName', 'Proposed Method');
hold on;
plot(noise_levels, data(:,2), '-s', 'LineWidth', 1.5, 'MarkerSize', 6, 'Color', [1.00, 0.50, 0.00], 'DisplayName', 'LS Method');
plot(noise_levels, data(:,3), '-^', 'LineWidth', 1.5, 'MarkerSize', 6, 'Color', [0.18, 0.63, 0.18], 'DisplayName', 'GN Method');
plot(noise_levels, data(:,4), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, 'Color', [0.84, 0.15, 0.16], 'DisplayName', 'QP Method');
plot(noise_levels, data(:,5), '-d', 'LineWidth', 1.5, 'MarkerSize', 6, 'Color', [0, 0, 0], 'DisplayName', 'uncalibration Method');
hold off;

% Customize axes
set(gca, 'FontName', 'Times New Roman', 'FontSize', 16, 'Box', 'off', 'TickDir', 'out', 'LineWidth', 1,'FontWeight', 'bold');
xlabel('Noise Level', 'FontSize', 16, 'FontName', 'Times New Roman','FontWeight', 'bold');
if strcmp(filename,'pose_error_simulate.fig')
    ylabel('e_{t}/mm', 'FontSize', 16, 'FontName', 'Times New Roman','FontWeight', 'bold');
else
    ylabel('e_{R}', 'FontSize', 16, 'FontName', 'Times New Roman','FontWeight', 'bold');
end
% title('E_{s}', 'FontSize', 16, 'FontName', 'Arial', 'FontWeight', 'normal');


% Add legend
legend('Location', 'northwest', 'FontSize', 12, 'Box', 'off');

% filename ='pose_error_simulate.fig';
savefig(fig1, filename);
% Save figure (optional, in high resolution for Nature-style publication)
print('-dpng', '-r300', 'methods_comparison.png');
 
end