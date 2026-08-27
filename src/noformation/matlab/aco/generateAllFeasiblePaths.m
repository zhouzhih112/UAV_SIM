%% 子函数3：生成所有 L 步可行路径
function allPaths = generateAllFeasiblePaths(startPos, L, map, N)
allPaths = {};
%UAV每个运动方向的下一步运动集合
dirs= [-1,1,2,0,1,1,1,1,8;
        -1,1,2,0,1,1,-1,0,3;
        -1,1,2,-1,-1,4,-1,0,3;
        0,-1,5,-1,-1,4,-1,0,3;
        0,-1,5,-1,-1,4,1,-1,6;
        0,-1,5,1,0,7,1,-1,6;
        1,1,8,1,0,7,1,-1,6;
        1,1,8,1,0,7,0,1,1];

% 第一层：第1步
currentList = {};
for d = 1:3
    np = startPos(1:2) + dirs(startPos(3),d*3-2:d*3-1);
    %判断UAV是否与其他UAV路径发生冲突
    
%     ad = sgmap{np(2),np(1)};  %0420
% && ismember(N_step+1,ad)== 0
    
    if ~isCollide(np, map, N) 
        np = [np,dirs(startPos(3),d*3)];
        currentList{end+1} = [startPos; np];
    end
end

if isempty(currentList)
%     fprintf('第一步不可行')
    return;
end

% 逐层扩展到 L 步
for step = 2:L
    nextList = {};
    for i = 1:length(currentList)
        path = currentList{i};
        cur = path(end,:);
        % 3方向扩展
        for d = 1:3
            np = cur(1:2) + dirs(cur(3),d*3-2:d*3-1);
%             ad = sgmap{np(2),np(1)};
            % && ismember(N_step+step,ad)== 0
            if ~isCollide(np, map, N) 
                np = [np,dirs(cur(3),d*3)];
                nextList{end+1} = [path; np];
            end
        end
    end
    currentList = nextList;
    if isempty(currentList)
        break;
    end
end

allPaths = currentList;


function c = isCollide(pos, map, N)
if pos(1)<1 || pos(1)>N || pos(2)<1 || pos(2)>N
    c = true;
else
    c = (map(pos(2), pos(1)) == 1);
end
end


end