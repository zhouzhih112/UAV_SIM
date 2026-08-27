%该函数用于进行多步探索路径生成
function [Gd_point] = multstepget(pos_U,grid_size,n_sp)
    Gd_point = {};
    path = pos_U(end,:);%获取UAV当前位置
    n1 = [];
    for k1 = 1 : n_sp
       zk = 1;
       path1 = [];
       n1 = [];
       if k1 == 1
           pos = feasible_pos(pos_U,grid_size);%一步路径点
           sumpos{zk} = pos;
           zk = zk + 1;
           n1 = [n1;size(pos,1)];
           for i = 1 : size(pos,1)
                path1(i,:) = [path,pos(i,:)];
           end
           if isempty(path1)
               break
           end
           path = path1;          
           n = n1;
       else
           js1 = 1;
           
           for i = 1 : size(n,1)
              
              pos1 =  sumpos{i};
              for j = 1 : size(pos1,1)
                 pos = feasible_pos(pos1(j,:),grid_size);%一步路径点
                 sumpos1{zk} = pos;
                 zk = zk + 1;
                 n1 = [n1;size(pos,1)];
                 if i ==1
                     for c = 1 : size(pos,1)
                         path1(js1,:) = [path(j,:),pos(c,:)];
                         js1 = js1 + 1;
                     end
                 else
                     for c = 1 : size(pos,1)
                         path1(js1,:) = [path(n(i-1)+j,:),pos(c,:)];
                         js1 = js1 + 1;
                     end
                 end
                
              end
            
           end
           path = path1;
           sumpos = sumpos1;
           sumpos1 = {};
           n = n1;
           n = cumsum(n);
       end  
    end
    if isempty(path1) == 0
        for i = 1 : size(path,1)
            lpath = path(i,:);
            jhpath = [];
            for j = 1 : 3 : size(lpath,2)
                jhpath = [jhpath;lpath(:,j:j+2)];
            end
             Gd_point{i} = jhpath(2:end,:);

        end
    end
%     if isempty(Gd_point) == 1
%         fprintf('UAV无路可走\n')
%     end
    
    
end