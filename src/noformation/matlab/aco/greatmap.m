%该函数用于创建不同地图环境
function [pos_uav,pos_goaly,pos_obs,grid_size,pos1_goal,sig_grid,omega, Sigma ] = greatmap(n_map, aco_cfg)
if nargin < 2
    aco_cfg = aco_default_config();
end
%  n_map = 2; %测试
%pos_goaly：真实坐标
%pos_goal:栅格坐标下索引
%pos1_goal：概率生成图坐标
if n_map == 1
    pos_uav = [10,2,1;1,16,7;15,19,3];%无人机初始位置和运动方向(8个运动方向）
    
    pos_goal = [5,16;5,11;5,5;8,15;10,5;10,10;10,16;15,5;19,10;15,15];%目标位置
    pos1_goal = [5,13;5,11;5,6;8,18;10,3;10,7;10,16;15,5;17,10;15,13];%目标概率图生成位置
    %障碍物位置
    pos_obs = [6,10;6,11;6,12;7,10;7,11;
               7,12;12,13;12,14;12,15;
               12,16;13,13;13,14;13,15;
               13,16];
    grid_size = 20;% 定义栅格地图大小
elseif  n_map == 2

        sig_grid = 1;%单个栅格代表的尺度 km      
        pos_uav = [5,2,1;
                   15,2,1;
                   25,2,1;
                   35,2,1;
                   45,2,1];%无人机初始位置和运动方向(8个运动方向）
     
        pos_goaly = [45,25;40,20;38,42;5,30;10,40;
                    25,35;15,45;25,45;30,20;15,15];%目标位置
                   
        pos1_goal = [45,25;40,20;38,42;5,30;10,40;
                    25,35;15,45;25,45;30,20;15,15];%目标概率图生成位置
                    
         omega = [0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1];%各目标高斯分量权重（满足sum(omega)=1，量化各区域贡献度）
      Sigma = [25, 0; 0, 25;  % 第1个分量协方差（x、y方向标准差50，扩散范围适中）
         25, 0; 0, 25;  % 第2个分量协方差（x、y方向标准差60，扩散范围稍大）
         16, 0; 0, 16; % 第3个分量协方差（x、y方向标准差40，扩散范围较小）
         25, 0; 0, 25;  
         25, 0; 0, 25;  
         16, 0; 0, 16;
         25, 0; 0, 25;  
         25, 0; 0, 25;  
         16, 0; 0, 16;
         16, 0; 0, 16]; 
        %给出长方形障碍物的X的范围和Y的范围
        obstacles_ls = [23,26,22,33;
                       30,40,32,36;
                       20,26,10,15;
                       5,15,20,23;
                       12,17,32,37;
                       35,45,10,18];
        pos_obs = obsPosjisuan(obstacles_ls,sig_grid);
        grid_size = 50;% 定义栅格地图大小
elseif n_map == 3
        sig_grid = 1;%单个栅格代表的尺度 km   
        grid_size = 100;% 定义栅格地图大小
        pos_uav = [5,2,1;
                   15,2,1;
                   25,2,1;
                   35,2,1;
                   45,2,1;
                   55,2,1;
                   65,2,1;
                   75,2,1;
                   85,2,1;
                   95,2,1];%无人机初始位置和运动方向(8个运动方向）
%        %随机产生目标位置
%        for i = 1 : 10
%         pos_goaly(i,1) =  randi([1, grid_size]);%随机产生x位置
%         pos_goaly(i,2) =  randi([1, grid_size]);%随机产生y位置
%        end
       pos_goaly = [11,52;95,45;
                    70,80;35,60;
                    52,65;70,40;
                    90,90;80,60;
                    13,82;50,90];%目标位置
        pos1_goal = [11,42;85,45;
                    70,70;35,50;
                    52,75;70,50;
                    90,80;80,70;
                    23,82;60,90];    %目标概率图生成位置
%          pos1_goal =  pos_goaly;           
      omega = [0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1,0.1];%各目标高斯分量权重（满足sum(omega)=1，量化各区域贡献度）
      Sigma = [100, 0; 0, 100;  % 第1个分量协方差（x、y方向标准差50，扩散范围适中）
         100, 0; 0, 100;  % 第2个分量协方差（x、y方向标准差60，扩散范围稍大）
         255, 0; 0, 255; % 第3个分量协方差（x、y方向标准差40，扩散范围较小）
         100, 0; 0, 100;  
         255, 0; 0, 255;  
         100, 0; 0, 100;  
         255, 0; 0, 255;  
         100, 0; 0, 100;  
         255, 0; 0, 255;
         100, 0; 0, 100]; 
        %给出长方形障碍物的X的范围和Y的范围
        obstacles_ls = [15,20,20,40;
                       20,35,70,85;
                       80,90,15,25;
                       70,75,50,70;
                       50,65,30,40;
                       30,35,30,50];
        pos_obs = obsPosjisuan(obstacles_ls,sig_grid);
elseif n_map == 4
        % village_recon.sdf 的 5km x 5km 搜索任务抽象。
        % 40x40 障碍拓扑保持不变；接口层按默认 125m/格转换到 ENU。
        % 八架 UAV 的初始格点与 Gazebo 出生位置保持一致。
        sig_grid = 1;
        grid_size = 40;
        pos_uav = [6,6,1;
                   6,7,1;
                   6,5,1;
                   5,7,1;
                   5,6,1;
                   5,5,1;
                   4,6,1;
                   4,7,1];
        % ACO 主循环本身按 size(pos_uav,1) 工作；这里只从地图预设中
        % 选择当前配置的 UAV 数量，不改动搜索、代价或信息素逻辑。
        pos_uav = pos_uav(1:aco_cfg.uav_count, :);

        % 搜索目标位于抽象障碍外围的可通行栅格。
        pos_goaly = [18,21;28,24;24,31;33,36;
                     14,15;31,17;20,35;36,29];
        pos1_goal = pos_goaly;
        omega = ones(1, size(pos_goaly,1)) / size(pos_goaly,1);
        Sigma = repmat([16,0;0,16], size(pos_goaly,1), 1);

        % 村庄建筑群拓扑的保守外接栅格。
        obstacles_ls = [20,22,20,22;
                        30,33,22,26;
                        22,26,32,36;
                        34,38,34,38];
        pos_obs = obsPosjisuan(obstacles_ls, sig_grid);
else
        error('greatmap:UnknownMap', 'Unsupported map id: %d', n_map);
end
%%
% 绘制地图
if ~aco_cfg.show_plots
    return
end
figure('Units','centimeters','Position',[10,10,23,23])
%先把障碍物位置转换成线性索引
%由于栅格比例不是1：1，所以这里绘图时要转换索引
n = grid_size/sig_grid;
grid_map = zeros(n);
%转换障碍物栅格索引
lin_id = sub2ind(size(grid_map),pos_obs(:,2),pos_obs(:,1));
grid_map(lin_id) = 1;%标出障碍物位置
imagesc(grid_map);
colormap([1 1 1; 0 0 0]); % 设置颜色映射，白色表示可通行，黑色表示障碍物
axis xy  %将Y轴方向反转
hold on

xlim([0.5, n + 0.5]);
ylim([0.5, n + 0.5]);
% 设置每200米显示一个刻度（关键修改）
tick_interval = 200;                  % 刻度间隔（米）
grid_per_tick = tick_interval / sig_grid;  % 每个刻度间隔包含的栅格数
% 计算刻度位置，确保包含最后一个点
xtick_positions = [1:grid_per_tick:n, n+0.5];  % 增加一个位置用于显示2000
ytick_positions = [1:grid_per_tick:n, n+0.5];
% 计算刻度标签，包含2000
tick_labels = 0:tick_interval:grid_size;  % 从0到2000，间隔200

n = size(pos_uav,1);
colors = lines(n);
a=1;
for i = 1 : size(pos_uav,1)
    uav_handles(a) = plot(pos_uav(i,1), pos_uav(i,2), 'o', 'MarkerSize', 10, ...
                         'MarkerFaceColor', colors(i,:), 'MarkerEdgeColor', 'k', ...
                         'DisplayName', sprintf('UAV %d', i));%绘制全部UAV初始位置
     a = a + 1;
end

for i = 1 : size(pos_goaly,1)
    uav_handles(a) = plot(pos_goaly(i,1),pos_goaly(i,2),'p','markersize',12,'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r', 'DisplayName', sprintf('目标位置'));%绘制全部目标位置
end
legend(uav_handles)
set(gca,'LooseInset',get(gca,'TightInset'))%去除空白边框
xlabel('X/km')
ylabel('Y/km')
movegui(gcf,'center');
set(gca,'FontSize',20);
set(gca, 'Position', [0.10 0.15 0.87 0.83]); % 图往上移，内部大小不变
lgd = legend;
lgd.FontSize = 14; 
lgd.Orientation = 'horizontal';
lgd.NumColumns = 6; % 分成5列

lgd.Box = 'off';%去掉图例外边框


box off     % 取消边框
ax1 = axes('Position',get(gca,'Position'),'XAxisLocation','top',...
    'YAxisLocation','right','Color','none','XColor','k','YColor','k');  % 设置坐标区
set(ax1,'XTick', [],'YTick', []);   % 去掉xy轴刻度


end
