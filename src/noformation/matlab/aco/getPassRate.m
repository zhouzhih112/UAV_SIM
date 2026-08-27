%% ===================== 函数1：局部可通行率计算 =====================
function P = getPassRate(pos, map, N, r)
    
    %计算可行运动范围内可通行栅格比例
    f = pos(3);
    dr = [-r,r,0,r;
           0,r,0,r;
          0,r,-r,r;
          0,r,-r,0;
         -r,r,-r,0;
         -r,0,-r,0;
         -r,0,-r,r;
         -r,0,0,r];
    x1 = max(1, pos(1)+dr(f,1));
    x2 = min(N, pos(1)+dr(f,2));
    y1 = max(1, pos(2)+dr(f,3));
    y2 = min(N, pos(2)+dr(f,4));
    
    localMap = map(y1:y2, x1:x2);
    freeNum = sum(localMap(:)==0);
    totalNum = (2*r)^2;%总数应按定值，因为如果已经到边缘位置，极有可能不可行
    P = freeNum / totalNum;
    
end