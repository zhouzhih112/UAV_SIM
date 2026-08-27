%该函数用于计算UAV下一步可走的路径点合集
function [next_pos] = feasible_pos(pos_U,grid_size)
global pos_obs
a = pos_U(end,3);%获取UAV当前移动方向
x = pos_U(end,1);
y = pos_U(end,2);
%%
% %把8个方向都算上
% next_pos = [x-1,y+1,2;x,y+1,1;x-1,y,3;x-1,y-1,4;x,y-1,5;x+1,y-1,6;x+1,y,7;x+1,y+1,8];
%%
if a == 1
    next_pos = [x-1,y+1,2;x,y+1,1;x+1,y+1,8];
elseif a == 2
    next_pos = [x-1,y+1,2;x,y+1,1;x-1,y,3];
elseif a == 3
    next_pos = [x-1,y+1,2;x-1,y-1,4;x-1,y,3];
elseif a == 4
     next_pos = [x,y-1,5;x-1,y-1,4;x-1,y,3];
elseif a == 5
     next_pos = [x,y-1,5;x-1,y-1,4;x+1,y-1,6];
elseif a == 6
     next_pos = [x,y-1,5;x+1,y,7;x+1,y-1,6];
elseif a == 7
     next_pos = [x+1,y+1,8;x+1,y,7;x+1,y-1,6];
elseif a == 8
     next_pos = [x+1,y+1,8;x+1,y,7;x,y+1,1];
end
%%
%判断路径点是否超出边界，超出去掉
b = [];%存储超出边界的点序号
for i = 1 : size(next_pos,1)
    pos = next_pos(i,:);
    if pos(1,1) > grid_size || pos(1,2) > grid_size ||  pos(1,1) < 1 || pos(1,2) < 1
        b = [b;i];
    end
end

if isempty(b) == 0
    next_pos(b,:) = [];
end
% %%
% b = [];%存储已走过的点序号
% %判断可行路径点是否已经走过
% for i = 1 : size(next_pos,1)
%   if ismember(next_pos(i,1:2),pos_U(:,1:2),'row') == 1
%        b = [b;i];
%   end
% end
% if isempty(b) == 0
%     next_pos(b,:) = [];
% end

%判断路径点是否过障碍
b = [];
for i = 1 : size(next_pos,1)
    pos = next_pos(i,:);
    if ismember(pos(1,1:2),pos_obs,'row') == 1
        b = [b;i];
    end
end

if isempty(b) == 0
    next_pos(b,:) = [];
end

%%
% if isempty(next_pos) ==1
%      fprintf('无可行路径点')
% end
end