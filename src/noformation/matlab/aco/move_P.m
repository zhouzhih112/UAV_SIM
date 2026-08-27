%该函数用于计算蚂蚁下一个要走的路径点
%参照论文：基于多蚁群系统的多无人机协同目标搜索方法
function [target] = move_P(next_pos,Prob1,tao,N_k)
%pos_U:UAV当前位置
%next_pos：第I个UAV下一步可走路径点

Alpha = -1;%越小起的作用越大，Beta和garma同理
Beta = -1;        
garma = -1;
U_tao = tao{N_k};%当前UAV信息素图
index = sub2ind(size(Prob1),next_pos(:,2),next_pos(:,1));
psi = -1;%其他蚁群信息素在该栅格处的最大值,初始化
%计算转移概率
for i = 1 : size(next_pos,1)
  
     for j = 1 : size(tao,2)
        o_yao = tao{j};
        if j ~= N_k
            if o_yao(index(i)) > psi
               psi = o_yao(index(i));%其他蚁群信息素在该栅格处的最大值
            end
        end
    end
       
    if psi == 0
         p(i) = 0;
    else
        p(i) = U_tao(index(i))^Alpha * Prob1(index(i))^Beta * psi^garma;
    end  
     if isnan(p(i)) == 1
        fprintf('信息素计算有误')
     end
    
end
% P = p./sum(p);%每个点的转移概率
% %轮盘赌选择要走的下一个点
% Pc = cumsum(P); %累计概率
% target_index = find(Pc >= rand); %
%贪婪算法选择下一个点
target_index = find(p==max(p));
target = next_pos(target_index(1),:);%选出下一步要走的栅格
% plot(target(1,1),target(1,2),'b*')
% hold on

end