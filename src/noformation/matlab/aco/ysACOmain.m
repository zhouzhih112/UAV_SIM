%2025-5-12
%对比1：多蚁群算法代码(参考论文：multi-type ant colony:the edge disjoint paths problem）
%静态环境原始多蚁群算法改进
clc
close all
global pos_obs
global ACO_SHOW_PLOTS
if ~exist('aco_cfg', 'var') || ~isstruct(aco_cfg)
    aco_cfg = aco_default_config();
end
validateAcoConfig(aco_cfg);
ACO_SHOW_PLOTS = aco_cfg.show_plots;
rng(aco_cfg.random_seed);
n_map = aco_cfg.map_id;%选择哪个地图
%主函数里路径规划按照栅格尺度规划，在规划完成后重新转换成现实坐标
[pos_uav,pos_goaly,pos_obs,grid_size,pos1_goal,sig_grid,omega, Sigma ] = greatmap(n_map, aco_cfg);
sg_size = grid_size/sig_grid;%栅格数量
n_uav = size(pos_uav,1);%无人机数量
Pos_u = pos_uav;
Pos_g = size(pos_goaly,1);%目标数量
n_goal = Pos_g;
R = 1/sig_grid;              % 探测半径km

P_d = 0.95;%检测概率
P_f = 0.05;%虚警概率

% for i = 1 : size(pos_obs,1)
% plot(pos_obs(i,1),pos_obs(i,2),'*')%绘制障碍物位置
% hold on
% end
% xlim([0,20]);
% ylim([0,20]);

%将障碍物
Prob1 = GL(grid_size,pos1_goal,omega,Sigma,sig_grid );%二维正态分布多目标概率图
grid_map = zeros(sg_size);
lin_id = sub2ind(size(grid_map),pos_obs(:,2),pos_obs(:,1));%先把障碍物位置转换成线性索引
Prob1(lin_id) = 0;%将障碍物位置的信息素设置为0
Prob_ys = Prob1;%最原始的多目标概率图
map_ob = zeros(sg_size,sg_size);%该地图用于单独显示环境中障碍物位置
map_ob(lin_id) = 1;%将障碍物位置标注为1


% % 绘制栅格地图
% grid_map(lin_id) = 1;%标出障碍物位置
% imagesc(grid_map);
% colormap([1 1 1; 0 0 0]); % 设置颜色映射，白色表示可通行，黑色表示障碍物
% axis xy  %将Y轴方向反转
% hold on
% for i = 1 : size(pos_goal,1)
%     plot(pos_goal(i,1),pos_goal(i,2),'k*')%绘制全部目标位置
% end
t0 = 1;%初始化信息素系数
tao = repmat({Prob1 * t0},1,n_uav);%初始化各蚁群信息素
Y_tao = tao;%最原始信息素一直不变

%%
% 自适应步长参数
Lmin = aco_cfg.min_lookahead;              % 最小探测步长
Lmax = aco_cfg.max_lookahead;              % 最大探测步长
k_l = aco_cfg.lookahead_gain;              % 非线性调节系数
evalWin = Lmax;%环境中障碍物密度的评估范围
z_ea = aco_cfg.goal_cluster_size;%高概率目标聚类子区域的边长
R_th = aco_cfg.guide_point_threshold;%指引点更新条件1：UAV与指引点距离小于阈值
%多蚁群算法主函数
N_v = n_uav;%种群数量
N_m = aco_cfg.ant_count;%每个种群中蚂蚁数量
ite = aco_cfg.iterations;%迭代次数
nit = aco_cfg.stage_iterations;
% nit = [10,20,40,60,80];
B_step = aco_cfg.path_steps;%变步长
njs = aco_cfg.random_start_stages;%决定蚁群初始位置在什么时候随机
rou = 0.1;%信息素挥发系数
k_tao = 0.3;%最优路径信息素更新系数
wu = 0;%目标函数中不加入高概率目标指引
best_Path = {};%存储迭代中每个种群的最优路径
best_J = 0;%初始化最优解
J_tol = [];%记录所有循环的代价函数
jl_J = [];%记录迭代中最优代价函数
step = B_step(1);%初始步长
j_s = 1;
sj_point = [0,0];
a11 = 0;
tic
for k = 1 : ite
    
    %在迭代中采用变步长
    if k > nit(j_s)
       
        j_s = j_s + 1;
        step = B_step(j_s);
    end
    dettao_path = cell(N_v,N_m);%初始化求Δt要存储的所有蚂蚁的路径
    max_J = 0; 
    for N_my = 1 : N_m %蚂蚁数量
        zm_path = {};%存储所有UAV最优组合       
 %-----所有UAV的位置同时产生放在A_point中，借此同时分配高概率目标点-----------------------------------%
       A_point = [];%初始化所有UAV初始位置
       for N_k = 1 : N_v
           
            if j_s < njs %前面蚂蚁位置均随机产生
               A_point(N_k,1) =  randi([1,sg_size]);%随机产生x位置
               A_point(N_k,2) =  randi([1,sg_size]);%随机产生y位置
               %判断生成的初始位置是否为障碍物，若是则重新生成
               index = sub2ind(size(Prob1),A_point(N_k,2),A_point(N_k,1));
               while Prob1(index) == 0 || any(ismember(A_point(N_k,1:2),sj_point,'rows'))==1
                    A_point(N_k,1) =  randi([1,sg_size]);%随机产生x位置
                    A_point(N_k,2) =  randi([1,sg_size]);%随机产生y位置
                    index = sub2ind(size(Prob1),A_point(N_k,2),A_point(N_k,1));
               end
                A_point(N_k,3) =  randi([1,8]);%随机产生运动方向
            else
                 wu = 1;%目标函数中高概率目标导引
                A_point(N_k,:) = pos_uav(N_k,:);%初始化，一条路径
            end
       end
       %---加入高概率目标导引信息素，前期短步长有，且每个UAV只有一个指引，后期不指引-----%
         
       [high_point] = goalxiyin(Prob1,A_point,z_ea);%改成多个UAV计算   
                
 %--------------------------------------------------------------------------------------------------%
 
%        sgmap = cell{grid_size,grid_size};%初始化UAV间防碰撞栅格0420
        %要所有UAV遍历一次作为一个解
        for N_k = 1 : N_v %UAV数量
            m_point = A_point(N_k,:);       
            pre_dgpath = {};%初始化前一步长，路径集合
            N_step = 1;%初始化步长
            jb_Prob = Prob1;%用于UAV在搜索时的目标概率更新
            while N_step < step
              
               %---------②自适应步长-----------%
              %计算可通行率
               P = getPassRate(m_point(end,:), map_ob, grid_size, evalWin);%局部区域可通行概率
               L = Lmin + round( (Lmax-Lmin) * (P^k_l) );%计算步长
               % 安全约束：前方1步撞障 → 强制最小步长
               % L步路径
              Gd_point = generateAllFeasiblePaths(m_point(end,:), L, map_ob, grid_size);
              if isempty(Gd_point) == 1
               
                %无路可走返回上一步重新寻路
                Gd_point = pre_dgpath(cellfun(@(x) ~isequal(x(end,:), m_point(end,:)), pre_dgpath));%去掉上一步中令UAV无路可走的路径点
                if isempty(Gd_point) == 1
%                      fprintf('UAV%d无路可走\n',N_k)
                     %随机产生的第一个点就无路可走的整合起来使后面不要再选
                     sj_point = [sj_point;m_point(:,1:2)];
                     a11 = a11 + 1;
                     
                     break  %UAV前面随机产生初始位置可能在障碍物边上，直接导致不可行，此时不再生成该路径
                end
                L =  pre_L; 
                m_point(end-pre_L+1:end,:) = [];
                N_step = N_step - L;
              end 
                       
              %选择UAV下一步要走的栅格 
              true_pos = mult_move_P2(Gd_point,Prob1,tao,N_k,high_point(N_k,:),wu);%0424  
%               hold on
%               plot(true_pos(:,1),true_pos(:,2),'r*')
               m_point = [m_point;true_pos];
               
               jb_Prob(sub2ind(size(Prob1),true_pos(:,2),true_pos(:,1))) = 0;%将UAV搜索位置更新为0
               %判断是否到高概率目标附近,若到达更新高概率目标
               if norm(true_pos(end,1:2)-high_point(N_k,:))<=2 
                   high_point(N_k,:) = goalxiyin(jb_Prob,true_pos(end,1:2),z_ea);
                   ast = 1;
               end
              
               
               %0420
%                for s1 = 1 : size(true_pos,1)
%                    sgmap{true_pos(s1,2),true_pos(s1,1)} = [sgmap{true_pos(s1,2),true_pos(s1,1)};N_step + s1]; %记录栅格在第几步被搜索
%                end
                            
               pre_dgpath = Gd_point;%存储上一步所有可行路径
               pre_L = L;%存储上一步步长
               N_step = N_step + L;
              %--------------------------------%            
            end  
            if size(m_point,1) == 1
               zm_path{N_k} = m_point;
               dettao_path{N_k,N_my} = m_point(:,1:2);
            else
              % 避障回退可能让实际路径短于阶段目标，按已有点数安全截取。
              planned_length = min(step, size(m_point,1));
              zm_path{N_k} = m_point(1:planned_length,:);
              dettao_path{N_k,N_my} = m_point(:,1:2);
            end
        end
        %计算发现目标数量，注意这里会将目标概率的更新也计算出来，先保留，用于下面全局概率更新
        [Belt1,fx,index7] = observefunc(pos_goaly,vertcat(zm_path{:}),R,P_d,P_f,Prob1);
        %计算单次代价函数
        J = cost(vertcat(zm_path{:}),grid_size,fx,n_goal); %区域覆盖收益+目标发现收益
       
        if J > max_J
            max_J = J;
            max_Path =  zm_path;
            max_Belt1 = Belt1;
            max_index7 = index7;
        end
    end
    %%
    %全局更新各种群信息素
          
    %计算(1-rou)*tao + rou *Δt
    tao = detPath(dettao_path,Prob1,tao,N_m,rou);
    for i = 1 : n_uav %UAV数量
        %限制tao的最大最小值
        tao{i}(tao{i}>1)=1;
        tao{i}(tao{i}<0)=10^(-4);
    end
        
%     for i = 1 : n_uav %UAV数量
%         b_path = max_Path{i};  
%         
% %         %原来仅按照最优路径更新
%         tao{i} = (1 - rou) * tao{i};%所有位置信息素进行挥发
%         index = sub2ind(size(Prob1),b_path(:,2),b_path(:,1));
%         tao{i}(index) = tao{i}(index) + exp(max_J/(1+max_J));%最优路径位置信息素加强           
%     
%     end
    %更新目标概率图更新
    Prob1(max_index7) = max_Belt1;

    %找出全局迭代最优解
    if max_J > best_J
        best_J = max_J;
       
        best_Path = max_Path;
        best_Belt1 = Belt1;
        best_index7 = index7;
    end
    %记录累积历史迭代的最优解
    jl_J(k) = best_J;
     
end
tim = toc;
%找出优搜索路径并绘图
fprintf('算法运算时间:%d\n',tim)
fprintf('最大价值为:%d\n',best_J)
%%
if aco_cfg.show_plots
    %绘制迭代曲线
    a = 1 :ite;
    figure
    plot(a',jl_J','r','linewidth',2)
    xlabel('迭代次数')
    ylabel('目标函数值')
    set(gca,'FontSize',16);
    box off     % 取消边框
    ax1 = axes('Position',get(gca,'Position'),'XAxisLocation','top',...
        'YAxisLocation','right','Color','none','XColor','k','YColor','k');  % 设置坐标区
    set(ax1,'XTick', [],'YTick', []);   % 去掉xy轴刻度

    %绘制搜索完成过后的目标概率地图
    plotgoalGL(sig_grid,grid_size,Prob1)

    %绘制结果图
    plottotal(grid_size,pos_obs,best_Path,Pos_u,pos_goaly,sig_grid)
end

 
 %
new_path = unique(vertcat(best_Path{:}), 'rows', 'stable');%去除组合中重复的路径点
n1 = size(new_path,1);
J1 = n1/grid_size^2;%区域覆盖度
fprintf('区域覆盖度为:%d\n',J1)
a1 = 0;
n2 = size(pos_goaly,1);
for i = 1 : n2
    dis = sqrt((pos_goaly(i,:)-new_path(:,1:2)).^2*[1;1]);%计算目标与UAV的距离
    pd = dis<=R;%判断有目标与在UAV探测范围内
    if ismember(1, pd)
        a1 = a1 + 1;
    end
end
fprintf('搜索到的目标数量为:%d\n',a1)

% 接口层：不改动上面的 ACO 搜索逻辑，只转换、导出并发送最终路径。
aco_result = exportAndPublishAcoPaths(best_Path, aco_cfg);
