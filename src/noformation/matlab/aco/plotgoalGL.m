function [] = plotgoalGL(sig_grid,map_size,p_prior_grid)


grid_size = sig_grid;           % 栅格边长（单位：m，论文场景：1600m/40=40m）
area_length = map_size;       % 搜索区域边长（单位：m，论文场景：1600m×1600m）

% 生成栅格中心点坐标矩阵（x、y轴对应论文图3.2的横、纵坐标）
[x_grid, y_grid] = meshgrid( (grid_size/2):grid_size:(area_length - grid_size/2), ...
                             (grid_size/2):grid_size:(area_length - grid_size/2) );

%% 4. 绘制先验目标存在概率地图（模仿论文图3.2的三维呈现形式）
figure('Position', [100, 100, 1000, 600]);
% 三维曲面图（x/y轴为栅格坐标，z轴为目标存在概率，贴合论文图3.2的z轴含义）
surf(x_grid, y_grid, p_prior_grid);
shading interp;  % 插值平滑，提升图像清晰度
colormap jet;    % 颜色映射（红色表示高概率，蓝色表示低概率，符合论文可视化逻辑）
colorbar;        % 颜色条（标注概率值范围，对应论文图3.2的z轴刻度）

% 图像标注（严格匹配论文图3.2的坐标轴含义）
xlabel('x / m', 'FontSize', 12);
ylabel('y / m', 'FontSize', 12);
zlabel('目标存在概率', 'FontSize', 12);
title('基于高斯混合模型的先验目标存在概率地图', 'FontSize', 14);
zlim([0.1, 0.9]);  % z轴范围限制，符合论文p_min=0.1、p_max=0.9的设置

% 视角调整（便于观察概率分布的空间特征，类似论文图3.2的三维视角）
view(45, 30);
grid on;



end