%该函数用于绘制总图
function [] = plottotal(grid_size,pos_obs,Best_Path,Pos_u,pos_goal,sig_grid)

% figure('Units','centimeters','Position',[10,10,20,20])
figure('Units','centimeters','Position',[10,10,23,23]);
movegui(gcf,'center');
grid_map = zeros(grid_size);
%先把障碍物位置转换成线性索引
lin_id = sub2ind(size(grid_map),pos_obs(:,2),pos_obs(:,1));
grid_map(lin_id) = 1;%标出障碍物位置
imagesc(grid_map);
colormap([1 1 1; 0 0 0]); % 设置颜色映射，白色表示可通行，黑色表示障碍物
axis xy  %将Y轴方向反转
hold on
n = size(Pos_u,1);
colors = lines(n);
a = 1;

for i = 1 : size(Pos_u,1)    
    uav_handles(a) = plot(Best_Path{i}(:,1),Best_Path{i}(:,2), '.-', 'MarkerSize', 10, ...
                         'MarkerFaceColor', colors(i,:),'MarkerEdgeColor', colors(i,:), ...
                         'DisplayName', sprintf('UAV %d路径', i));%绘制全部UAV路径
     a = a + 1;
    
end

for i = 1 : size(Pos_u,1)
    
    uav_handles(a) = plot(Pos_u(i,1), Pos_u(i,2), 'o', 'MarkerSize', 10, ...
                         'MarkerFaceColor', colors(i,:), 'MarkerEdgeColor', 'k', ...
                         'DisplayName', sprintf('UAV %d', i));%绘制全部UAV初始位置
     a = a + 1;
end

for i = 1 : size(pos_goal,1)
    uav_handles(a) = plot(pos_goal(i,1),pos_goal(i,2),'p','markersize',12,'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r', 'DisplayName', sprintf('目标位置'));%绘制全部目标位置
end


legend(uav_handles)
set(gca,'LooseInset',get(gca,'TightInset'))%去除空白边框
xlabel('X/km')
ylabel('Y/km')
set(gca,'FontSize',20);
set(gca, 'Position', [0.10 0.23 0.87 0.75]); % 图往上移，内部大小不变
lgd = legend;
lgd.FontSize = 14; 
lgd.Orientation = 'horizontal';
lgd.NumColumns = 4; % 分成5列
lgd.Box = 'off';%去掉图例外边框


box off     % 取消边框
ax1 = axes('Position',get(gca,'Position'),'XAxisLocation','top',...
    'YAxisLocation','right','Color','none','XColor','k','YColor','k');  % 设置坐标区
set(ax1,'XTick', [],'YTick', []);   % 去掉xy轴刻度



end