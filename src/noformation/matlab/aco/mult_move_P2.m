%该函数用于计算蚂蚁下一个要走的路径点
function [target] = mult_move_P2(Gd_point,Prob1,tao,N_k,high_point,wu)
%Fj_tao:最近目标释放信息素对UAV具有吸引作用
%pos_oU:集群其他UAV当前位置
%Gd_point：第I个UAV可行路径集合
U_tao = tao{N_k};%当前UAV信息素图
Alpha = 1;%该值越小，该项影响越大
Beta = 2;%该值越小，该项影响越大
garma = -5;%其他蚁群信息素是负面影响
san = 1;
%计算转移概率
for i = 1 : size(Gd_point,2)
    next_path =  Gd_point{i};
    index = sub2ind(size(Prob1),next_path(:,2),next_path(:,1));%一整条路径的位置索引
    for j = 1 : size(tao,2)
        o_yao = tao{j};
        max_otao(j,:) = o_yao(index);
    end
    max_otao(N_k,:) = [];
%     psi =  prod(max(max_otao));               %其他蚁群的路径信息素总量（相乘）
%     %计算路径点信息素总量（相乘）
%     path_tao = prod(U_tao(sub2ind(size(Prob1),next_path(:,2),next_path(:,1))));
%     %计算路径点启发式信息素总量（相乘）
%     path_prob = prod( Prob1(sub2ind(size(Prob1),next_path(:,2),next_path(:,1))));
  
    psi =  sum(max(max_otao));               %其他蚁群的路径信息素最大值的总量
    %计算路径点信息素总量
    path_tao = sum(U_tao(sub2ind(size(Prob1),next_path(:,2),next_path(:,1))));
    %计算路径点启发式信息素总量
    path_prob = sum( Prob1(sub2ind(size(Prob1),next_path(:,2),next_path(:,1))));
    
    if wu == 1
        %计算与高概率目标的距离
        ds = norm(next_path(end,1:2)-high_point);
        if ds == 0
            miu = 1;
        else
             miu = 1/ds;
        end
        p(i) = path_tao^Alpha * path_prob^Beta * psi^garma * miu^san;%UAV没有被任何目标选中，则不加入目标吸引信息素
    else
        p(i) = path_tao^Alpha * path_prob^Beta * psi^garma;%UAV没有被任何目标选中，则不加入目标吸引信息素
    end
  
end

P = p./sum(p);%每个点的转移概率
%轮盘赌选择要走的下一个点
Pc = cumsum(P); %累计概率
target_index = find(Pc >= rand); %
target_path = Gd_point{target_index(1)};%选出下一步要走的路径
target = target_path(2:end,:);%选出下一步要走的栅格
% plot(target(1,1),target(1,2),'b*')
% hold on

end