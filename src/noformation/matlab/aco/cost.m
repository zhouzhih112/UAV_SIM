%代价函数
function [J] = cost(M_path,grid_size,fx,n2)
%J:单个种群的最优代价
%N_m:蚂蚁总数
%区域覆盖度+找到目标数量

new_path = unique(M_path, 'rows', 'stable');%去除组合中重复的路径点
n1 = size(new_path,1);
J1 = n1/grid_size^2;%区域覆盖度
J2 = fx/n2;%目标找到数量
J = J1 + J2;
end