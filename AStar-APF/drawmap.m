function basic_drawing = drawmap(m,n,MAP,path_opt_new)
%DRAWMAP 此处显示有关此函数的摘要
%   此处显示详细说明
obs_index=[];
for index=1:m*n
    if ~MAP(index)
        obs_index(end+1)=index;
    end
end
for k=1:length(obs_index)
   [i,j]=ind2sub(size(MAP), obs_index(k)); 
   obs(k,1)=i;
   obs(k,2)=j;
end

start_node = [1, 1];
target_node = [20, 20];
%obs = [4,2; 4,3; 4,4];

for i = 1:m
    plot([0,n], [i, i], 'k');
    hold on
end
    
for j = 1:n
     plot([j, j], [0, m], 'k');
end

axis equal
xlim([0, n]);
ylim([0, m]);

% 绘制障碍物、起止点颜色块
fill([start_node(1)-1, start_node(1), start_node(1), start_node(1)-1],...
    [start_node(2)-1, start_node(2)-1 , start_node(2), start_node(2)], 'g');   %上列为4个横坐标，下列为4个对应的纵坐标，形成4个点，包围一个正方形

fill([target_node(1)-1, target_node(1), target_node(1), target_node(1)-1],...
    [target_node(2)-1, target_node(2)-1 , target_node(2), target_node(2)], 'r');

for i = 1:size(obs,1)
    temp = obs(i,:);
    fill([temp(1)-1, temp(1), temp(1), temp(1)-1],...
        [temp(2)-1, temp(2)-1 , temp(2), temp(2)], 'k');
end
plot(path_opt_new(:,1), path_opt_new(:,2), 'k');

end

