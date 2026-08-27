%该函数用于给UAV确定一个高概率目标吸引位置
function [high_point] = goalxiyin(Prob1,pos_uav,n2)
%n2:子区域边长  
global pos_obs
%对目标存在概率地图聚类以确定目标存在概率高的区域
n = size(Prob1,1);
n1 = n/n2;%聚类后的地图大小
result = [];
% 遍历每个子块并求和
for i = 1:n1
    for j = 1:n1
        % 计算当前子块在原矩阵中的行、列范围
        row_start = (i-1)*n2 + 1;
        row_end = i*n2;
        col_start = (j-1)*n2 + 1;
        col_end = j*n2;
         %将坐标换到原矩阵
        rows_y = n2 * i - floor(n2/2);
        cols_x = n2 * j - floor(n2/2);
        
        % 子块求和并赋值给结果矩阵：得到的就是子区域的目标存在概率值
        Ps  = sum(sum(Prob1(row_start:row_end, col_start:col_end)));
        result = [result;cols_x,rows_y,Ps];%存放子区域中心位置和子区域目标存在概率值
        
    end
end

%剔除聚类到障碍物上的高概率位置
b =[];
for i = 1 : size(result,1)
    pos = result(i,1:2);
    if ismember(pos,pos_obs,'row') == 1
        b = [b;i];
    end
end
result(b,:) = [];

%找出指引目标点
for i = 1 : size(pos_uav,1)
    distances = sqrt(sum((result(:,1:2) - pos_uav(i,1:2)).^2, 2)); %计算UAV与各子区域中心的距离
    distances(distances<=2) = -1;
    ui = result(:,3)./distances;%效用函数：概率收益 / 距离成本
    [~,r_i]= max(ui);
    high_point(i,:) = result(r_i,1:2);%指引目标点
    result(r_i,:) = [];%去掉被选中的指引点
end

    %绘制高概率目标位置
%      plot(high_point(:,1),high_point(:,2),'r*')

end