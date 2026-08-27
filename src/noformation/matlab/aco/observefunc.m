%该函数用于仿真中生成观测值g,
%采用方法【上帝视角（已知真实目标状态）+概率随机采样】模拟传感器的真实随机特性
%输出g=1,观测到，g=0，未观测到//作为中间变量不再输出
%输出P：观测似然概率，对目标是否检测到的似然概率（可理解为猜测的结果）
%输出Belt1：基于贝叶斯更新的目标概率更新结果。
function [Belt1,fx,index] = observefunc(T_pos,uav_pos,R,P_d,P_f,Belt)
%输入：目标位置、UAV位置、探测半径、检测概率、虚警概率、先验概率
index = sub2ind(size(Belt),uav_pos(:,2),uav_pos(:,1));
Belt1 = [];
fx = 0;
cs2 = 0;%存储发现目标位置
for i = 1 : size(uav_pos,1)
    rd = rand(1,1);%随机数【0，1】
    g = 0;%默认未检测到
    in = index(i);
    %判断地图中所有目标与UAV的距离，只要有一个在探测半径内，就说明存在
    dis = sqrt((uav_pos(i,1:2)-T_pos).^2*[1;1]);%计算目标与UAV的距离
    pd = dis<=R;%判断有目标与在UAV探测范围内

    %已知地图中真实存在目标
    if ismember(1, pd)
        %目标在探测范围内
        if rand <= P_d
            g = 1;
        end

        if g == 1 
            P = P_d; %目标在探测范围内且检测到
            %记录目标检测到的数量
            cs1 = find(pd==1);%存储发现的目标，防止在多个位置出发现同一个目标
            if ismember(cs1,cs2) == 0
              cs2 = [cs2,cs1];
              fx = fx + 1;
            end
        else
            P = 1-P_d;%目标在探测范围内但未检测到
        end


    else
         %目标在探测范围外，仅虚警
         if rand <= P_f
            g = 1;
         end

        if g == 1 
            P = P_f; %目标不在探测范围内但检测到
        else
            P = 1-P_f;%目标不在探测范围内且未检测到
        end

    end
    %根据先验概率Belt、似然概率P，计算后验概率Belt1（归一化后的）
    %后验概率就是目标概率更新后的结果
    %更新目标存在概率
    if g == 1
        Belt1(i) = (P_d*Belt(in))/(P_d*Belt(in)+P_f*(1-Belt(in)));
    else
        Belt1(i) = ((1-P_d)*Belt(in))/((1-P_d)*Belt(in)+(1-P_f)*(1-Belt(in)));
    end
end
end