%该函数用于生成多目标概率图
function p_prior_grid = GL(map_size,pos_goal,omega,Sigma,sig_grid)
global ACO_SHOW_PLOTS
%% 基于高斯混合模型（GMM）的目标分布概率图生成
% 核心功能：生成与论文图3.2场景一致的1600m×1600m区域、40×40栅格的先验目标存在概率地图
% 参考文献依据：论文1.2.1节提及文献[9]“高斯混合模型近似先验目标存在概率”

% clear; clc; close all;

%% 1. 论文场景参数设置（严格匹配3.3.2节图3.2场景）
Lx = map_size/sig_grid;                  % 栅格行数（论文3.3.2节：40×40栅格）
Ly = map_size/sig_grid;                  % 栅格列数
grid_size = sig_grid;           % 栅格边长（单位：m，论文场景：1600m/40=40m）
area_length = map_size;       % 搜索区域边长（单位：m，论文场景：1600m×1600m）

% 生成栅格中心点坐标矩阵（x、y轴对应论文图3.2的横、纵坐标）
[x_grid, y_grid] = meshgrid( (grid_size/2):grid_size:(area_length - grid_size/2), ...
                             (grid_size/2):grid_size:(area_length - grid_size/2) );
% 转换为二维坐标向量（每一行对应一个栅格的(x,y)坐标）
grid_coords = [x_grid(:), y_grid(:)];
n_grid = Lx * Ly;         % 总栅格数（40×40=1600个）

%% 2. 高斯混合模型（GMM）参数设置（参考论文文献[9]多模态拟合思路）
K = size(pos_goal, 1);                % 高斯分量个数
% omega = [0.1, 0.1, 0.1,0.1, 0.1, 0.1,0.1, 0.1, 0.1,0.1];% 各高斯分量权重（满足sum(omega)=1，量化各区域贡献度）
mu = pos_goal;         % 第3个高斯分量中心（对应目标高概率区域3）
% Sigma = [25000, 0; 0, 25000;  % 第1个分量协方差（x、y方向标准差50m，扩散范围适中）
%          36000, 0; 0, 36000;  % 第2个分量协方差（x、y方向标准差60m，扩散范围稍大）
%          16000, 0; 0, 16000;
%          25000, 0; 0, 25000;  
%          36000, 0; 0, 36000;  
%          16000, 0; 0, 16000;
%          25000, 0; 0, 25000;  % 第1个分量协方差（x、y方向标准差50m，扩散范围适中）
%          36000, 0; 0, 36000;  % 第2个分量协方差（x、y方向标准差60m，扩散范围稍大）
%          16000, 0; 0, 16000;
%           16000, 0; 0, 16000;]; % 第3个分量协方差（x、y方向标准差40m，扩散范围较小）

%% 3. 计算每个栅格的先验目标存在概率（GMM概率叠加）
p_prior = zeros(n_grid, 1);  % 存储每个栅格的先验概率
for k = 1:K
    % 提取第k个高斯分量的参数
    mu_k = mu(k, :);
    Sigma_k = reshape(Sigma((k-1)*2+1:k*2, :), 2, 2);  % 转换为2×2协方差矩阵
    omega_k = omega(k);
    
    % 计算该分量在所有栅格上的概率密度（多元高斯分布）
    % 注：mvnpdf为MATLAB内置多元正态分布概率密度函数，贴合GMM数学模型
    pdf_k = mvnpdf(grid_coords, mu_k, Sigma_k);
    
    % 累加各分量概率（加权求和，符合GMM数学模型：p = sum(omega_k * pdf_k)）
    p_prior = p_prior + omega_k * pdf_k;
end

% 概率归一化（确保所有栅格概率∈(0,1)，符合论文2.2.1节概率范围要求）
p_prior = p_prior / max(p_prior) * 0.8 + 0.1;  % 缩放至[0.1, 0.9]，避免极端值

% 转换为栅格矩阵（匹配x_grid/y_grid维度，用于绘图）
p_prior_grid = reshape(p_prior, Lx, Ly);

%% 4. 绘制先验目标存在概率地图（模仿论文图3.2的三维呈现形式）
if isempty(ACO_SHOW_PLOTS) || ACO_SHOW_PLOTS
figure('Units','centimeters','Position',[10,10,20,20])
movegui(gcf,'center');
% figure('Position', [100, 100, 1000, 600]);
% 三维曲面图（x/y轴为栅格坐标，z轴为目标存在概率，贴合论文图3.2的z轴含义）
surf(x_grid, y_grid, p_prior_grid);
shading interp;  % 插值平滑，提升图像清晰度
colormap jet;    % 颜色映射（红色表示高概率，蓝色表示低概率，符合论文可视化逻辑）
colorbar;        % 颜色条（标注概率值范围，对应论文图3.2的z轴刻度）

% 图像标注（严格匹配论文图3.2的坐标轴含义）
xlabel('X(km)');
ylabel('Y(km)');
zlabel('目标存在概率');
% title('基于高斯混合模型的先验目标存在概率地图', 'FontSize', 14);
zlim([0.1, 0.9]);  % z轴范围限制，符合论文p_min=0.1、p_max=0.9的设置
set(gca,'LooseInset',get(gca,'TightInset'))%去除空白边框
set(gca,'FontSize',20);
% 视角调整（便于观察概率分布的空间特征，类似论文图3.2的三维视角）
view(2);
grid on;
end






















% %%
% %根据目标初始位置计算其联合概率密度函数
% % 创建x和y坐标网格
% [X, Y] = meshgrid(1:grid_size, 1:grid_size);
% %多个目标的概率地图融合
% Prob1 = zeros(grid_size,grid_size);%混合概率图
% for i = 1 : size(pos_goal,1)
%     target_x = pos_goal(i,1);
%     target_y = pos_goal(i,2);
%     % 计算每个网格点到目标位置的距离
%     dist = [];
%     dist = sqrt((X - target_x).^2 + (Y - target_y).^2);
%     % 定义标准差
%     sigma = 1;
%     % 计算正态分布概率
%     prob = exp(-dist.^2 / (2 * sigma^2)) / (2 * pi * sigma^2);
%     Prob1 = prob + Prob1;%混合概率图
%     
% end
% % 归一化概率，使其总和为1
% Prob1 = Prob1 / sum(Prob1(:));
% % Prob1 = exp(Prob1);
% %%
% %使用一系列基函数逼近
% % 1. 初始化参数（可根据需求调整）
% 
% % 基函数中心：随机生成 n 个二维点（x,y）
% x_centers = pos_goal;  
% n = size(pos_goal,1);  % 基函数数目
% % 权重：随机生成后归一化，满足 sum(omega)=1
% omega = rand(n, 1); 
% omega = omega / sum(omega);  
% 
% % 2. 定义逼近基函数（这里用高斯函数，可替换为阶跃函数等）
% delta_fun = @(x, center, sigma) exp(-sum((x - center).^2, 2)/(2*sigma^2)) / (2*pi*sigma^2);
% sigma = 1;  % 高斯函数的标准差，控制“局部性”
% 
% % 3. 定义分布函数 f(x)：对输入点集 x，计算加权基函数和
% f_fun = @(x) arrayfun(@(i) omega(i) * delta_fun(x, x_centers(i,:), sigma), 1:n, 'UniformOutput', false);
% f_fun = @(x) sum(cell2mat(f_fun(x)), 2);
% 
% % 4. 测试：在网格点计算 f(x)，并验证概率积分
% % 生成网格点
% [X, Y] = meshgrid(0:1:200, 0:1:200);
% x_grid = [X(:), Y(:)];  
% % 计算 f(x) 在网格点的值
% f_vals = f_fun(x_grid);  
% 
% % 5. 计算局部区域概率（示例：取中心在原点，边长 2 的正方形区域 S）
% S = [30, 50, 20, 30];  % [xmin, xmax, ymin, ymax]
% idx = (x_grid(:,1)>=S(1) & x_grid(:,1)<=S(2) &...
%        x_grid(:,2)>=S(3) & x_grid(:,2)<=S(4));
% p_S = trapz(trapz(reshape(f_vals(idx), length(unique(Y(idx))), [])')); 
% 
% % 6. 验证全局概率归一性（积分整个区域 R^2）
% p_total = trapz(trapz(reshape(f_vals, length(unique(Y)), []))');
% fprintf('全局概率积分：%.4f（理论应为 1，因 omega 归一化 + 基函数归一化）\n', p_total);
% fprintf('区域 S 内概率：%.4f\n', p_S);
% 
% % 7. 可视化 f(x) 分布
% figure; 
% surf(X, Y, reshape(f_vals, size(X)));
% xlabel('x'); ylabel('y'); zlabel('f(x)');
% title('分布函数 f(x) 可视化（高斯基函数）');
% shading interp; colorbar;

%%
% % 显示概率图
% figure
% imagesc(Prob1);
% colorbar;
% title('目标正态分布概率图');
% xlabel('X坐标');
% ylabel('Y坐标');
% set(gca, 'XTick', 1:grid_size, 'YTick', 1:grid_size); 
