function [tao] = detPath(C,Prob1,tao,N_m,rou)
%将元胞转换成目标概率

n_uav = size(tao,2);
rows = n_uav;
cols = N_m;%蚂蚁数量
% ====================== 2. 预分配存储结果 ======================
sum_self = zeros(rows, cols);       % 指标1：自身求和
sum_same_row = zeros(rows, cols);   % 指标2：同行其他元胞相同值求和
mean_other_row = zeros(rows, cols); % 指标3：其他行元胞相同值求和的均值

% ====================== 3. 逐元胞计算 ======================
for i = 1:rows          % 遍历每一行
    TA = tao{i};
    for j = 1:cols      % 遍历每一列
    
        % -------------------- 指标1：当前元胞自身求和 --------------------
        current_cell = C{i,j};
        new_path = unique(current_cell(:,1:2), 'rows', 'stable');%去除组合中重复的路径点
        index = sub2ind(size(Prob1),new_path(:,2),new_path(:,1));
        sum_self(i,j) = sum(Prob1(index));%当前路径目标存在概率求和

        % -------------------- 指标2：同行其他元胞相同元素求和 --------------------
        same_row_total = 0;
        % 遍历同行所有其他列
         
        for k = 1:cols
          
           if k == j, continue; end % 跳过自己
            other_cell = C{i,k};
            % 找经过相同的栅格
            index1 = unique(sub2ind(size(TA),other_cell(:,2),other_cell(:,1)), 'rows', 'stable');
            index2 = intersect(index1, index);
            same_row_total = same_row_total + sum(TA(index2));
        end
        sum_same_row(i,j) = same_row_total;

        % -------------------- 指标3：其他行所有元胞相同值求和的均值 --------------------
        other_sum_list = [];
        % 遍历所有其他行
        for m = 1:rows
            OTA = tao{m};
            if m == i, continue; end % 跳过本行
            % 遍历其他行所有列
            for n = 1:cols
               other_cell = C{m,n};
               index1 = unique(sub2ind(size(OTA),other_cell(:,2),other_cell(:,1)), 'rows', 'stable');
               index2 = intersect(index1, index);
               other_sum_list = [other_sum_list, sum(OTA(index))];
            end
        end
        % 求均值（空值时为0）
        if isempty(other_sum_list)
            mean_other_row(i,j) = 0;
        else
            mean_other_row(i,j) = mean(other_sum_list);
        end
    end
end

%整合所有被搜索过的栅格
M = vertcat(C{:});
new_M = unique(M, 'rows', 'stable');%去除组合中重复的路径点
index = sub2ind(size(Prob1),new_M(:,2),new_M(:,1));
%更新所有栅格中不同种群的信息素值
Q = 0.5;%信息素强度
%% ========== 2. 按公式更新信息素 ==========
for j = 1:size(index,1)          % 遍历每个网格
    for k = 1:n_uav      % 遍历每个种群
        
        % ---------- 步骤1：计算delta_tau_l（单只蚂蚁贡献） ----------
        delta_tau_l = zeros(N_m, 1);
        for l = 1:N_m   % 遍历种群内每只蚂蚁
            current_cell = C{k,l};
            in = sub2ind(size(Prob1),current_cell(:,2),current_cell(:,1));
            if any(ismember(index(j),in))==1
                % 公式(7)：蚂蚁经过网格j，按公式计算
                delta_tau_l(l) = Q * sum_self(k,l) * sum_same_row(k,l) / mean_other_row(k,l);
            else
                % 公式(7)：没经过网格j，信息素贡献为0
                delta_tau_l(l) = 0;
            end
        end
        
        % ---------- 步骤2：公式(6)：求和得到delta_tau(j,k) ----------
        delta_tau_jk = sum(delta_tau_l);
        
        % ---------- 步骤3：公式(5)：更新信息素 ----------
        tao{k}(index(j)) = (1 - rou) * tao{k}(index(j)) + tao{k}(index(j)) * delta_tau_jk;
    end
end


end