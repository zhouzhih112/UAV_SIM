%该函数用于给出障碍物的坐标
function [pos_obs] = obsPosjisuan(pos_obsxing,sig_grid)
pos_obs = [];
for k = 1 : size(pos_obsxing,1)
    pos = pos_obsxing(k,:);
    for i = pos(1):sig_grid:pos(2)
        for j = pos(3): sig_grid:pos(4)
            pos_obs = [pos_obs;i,j];  
        end
    end 
end

end