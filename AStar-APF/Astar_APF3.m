 %% A*部分
clc
clear
close all

%% 画地图
tic
% 栅格地图的行数、列数定义
m = 20;   % 地图行数
n = 20;   % 地图列数
load MAP;     % 这里可以替换为自己的地图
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

start_node = [10, 0];   % 起点
target_node = [10,20];   % 终点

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

%% 预处理

% 初始化closeList
closeList = start_node;
closeList_path = {start_node,start_node};
closeList_cost = 0;
child_nodes = child_nodes_cal(start_node, m, n, obs, closeList);  

% 初始化openList
openList = child_nodes;
for i = 1:size(openList,1)
    openList_path{i,1} = openList(i,:);
    openList_path{i,2} = [start_node;openList(i,:)];
end

for i = 1:size(openList, 1)
    g = norm(start_node - openList(i,1:2));
    h = abs(target_node(1) - openList(i,1)) + abs(target_node(2) - openList(i,2));
    f = g + h;
    openList_cost(i,:) = [g, h, f];
end

%% 开始搜索
% 从openList开始搜索移动代价最小的节点
[~, min_idx] = min(openList_cost(:,3));
parent_node = openList(min_idx,:);

%% 进入循环
flag = 1;
while flag   
    
    % 找出父节点的忽略closeList的子节点
    child_nodes = child_nodes_cal(parent_node, m, n, obs, closeList); 
    
    % 判断这些子节点是否在openList中，若在，则比较更新；没在则追加到openList中
    for i = 1:size(child_nodes,1)
        child_node = child_nodes(i,:);
        [in_flag,openList_idx] = ismember(child_node, openList, 'rows');   %in_flag=1则该child_node节点在openList中，openList_idx保存openList中第几位与child_node节点相同
        g = openList_cost(min_idx, 1) + norm(parent_node - child_node);
        h = abs(child_node(1) - target_node(1)) + abs(child_node(2) - target_node(2));
        f = g+h;
        
        if in_flag   % 若在，比较更新g和f        
            if g < openList_cost(openList_idx,1)
                openList_cost(openList_idx, 1) = g;
                openList_cost(openList_idx, 3) = f;
                openList_path{openList_idx,2} = [openList_path{min_idx,2}; child_node];
            end
        else         % 若不在，追加到openList
            openList(end+1,:) = child_node;
            openList_cost(end+1, :) = [g, h, f];
            openList_path{end+1, 1} = child_node;
            openList_path{end, 2} = [openList_path{min_idx,2}; child_node];
        end
    end
   
    
    % 从openList移除移动代价最小的节点到 closeList
    closeList(end+1,: ) =  openList(min_idx,:);
    closeList_cost(end+1,1) =   openList_cost(min_idx,3);
    closeList_path(end+1,:) = openList_path(min_idx,:);
    openList(min_idx,:) = [];
    openList_cost(min_idx,:) = [];
    openList_path(min_idx,:) = [];
 
    % 重新搜索：从openList搜索移动代价最小的节点
    [~, min_idx] = min(openList_cost(:,3));
    parent_node = openList(min_idx,:);
    
    pt_flag=parent_target_cal(parent_node,target_node,obs);
    
    % 判断是否搜索到终点
    if parent_node == target_node
        closeList(end+1,: ) =  openList(min_idx,:);
        closeList_cost(end+1,1) =   openList_cost(min_idx,1);
        closeList_path(end+1,:) = openList_path(min_idx,:);
        flag = 0;
    end
end
    

%% 画A星路径
path_opt = closeList_path{end,2};

path_opt_new = PathOptimization(path_opt,obs);

scatter(path_opt_new(:,1)-0.5, path_opt_new(:,2)-0.5, 'k');
plot(path_opt_new(:,1)-0.5, path_opt_new(:,2)-0.5, 'k');
cla

%% A*部分结束  APF部分参数
pp=0;
Num_point=0;
moving_obs = [4.7,12,0,0];     %移动障碍物初始位置

flag_mo=1;                  %移动障碍物移动方向标志位
D=2;                        %变化步长参数
longtitude=0;               %总长度为longtitude
longdiedai=0;                   %迭代次数为
%% APF部分
for k=1:length(path_opt_new(:,1))-1
    
    Path=[];
    
    % 画地图

    % 栅格地图的行数、列数定义
    
    if k==1
        P0 = [path_opt_new(k,1),path_opt_new(k,2),0,1];
    else
        P0 = Pi;
    end
    
    Pg = [path_opt_new(k+1,1),path_opt_new(k+1,2),0,0];      % 子目标位置

    obs(:,3)=0;
    obs(:,4)=0;
    Pobs=[obs;moving_obs];


    P = [Pobs;Pg];         % 将目标位置和障碍物位置合放在一起

    Eta_att =5;            % 计算引力的增益系数
    Eta_rep_ob =15;        % 计算斥力的增益系数
    Eta_rep_edge = 50;     % 计算边界斥力的增益系数
    Eta_rev_ob=20;         % 计算速度势场斥力的增益系数

    d0 =6;                 % 障碍影响距离
    N = size(P,1);         % 障碍与目标总计个数
    len_step = 0.1;        % 步长
    Num_iter = 100;        % 最大循环迭代次数

    %% ***************初始化结束，开始主体循环******************
    Pi = P0;               %将车的起始坐标赋给Xi
    i = 0;
    diedai=0;      
    while sqrt((Pi(1)-P(N,1))^2+(Pi(2)-P(N,2))^2) > 0.9
        i = i + 1;
        diedai=diedai+1;
        Num_point=Num_point+1;
        step=step_cal(Pobs,len_step,D,Pi);
        Path(i,:) = Pi;    % 保存车走过的每个点的坐标
        Path_all(Num_point,:) = Pi;
  
        %绘制地图
        for I = 1:m
            plot([0,n], [I, I], 'k');
            hold on
        end

        for J = 1:n
             plot([J, J], [0, m], 'k');
        end

        axis equal
        xlim([0, n]);
        ylim([0, m]);

        % 绘制障碍物、起止点颜色块
        fill([start_node(1)-1, start_node(1), start_node(1), start_node(1)-1],...
            [start_node(2)-1, start_node(2)-1 , start_node(2), start_node(2)], 'g');

        fill([Pg(1)-1, Pg(1),Pg(1), Pg(1)-1],...
            [Pg(2)-1, Pg(2)-1 , Pg(2), Pg(2)], 'r');

        for I = 1:size(Pobs,1)-1
            temp = Pobs(I,:);
            fill([temp(1)-1,temp(1), temp(1), temp(1)-1],...
                [temp(2)-1, temp(2)-1 , temp(2), temp(2)], 'k');
        end
        if k~=1 || i~=1
            plot(Path_all(:,1)-0.5,Path_all(:,2)-0.5, 'r');%路径点
            pp=1;
        end
        plot(path_opt_new(:,1)-0.5, path_opt_new(:,2)-0.5,'--','Color','b');


        [flag_mo,moving_obs] = moving_obs_cal(flag_mo,moving_obs);  %计算移动障碍物位置
        P(I+1,:)=moving_obs;
        rectangle('Position',[moving_obs(1)-0.5-0.3,moving_obs(2)-0.5-0.3,0.6,0.6],'Curvature',1,'FaceColor','k')   %画出移动障碍物

       %Path_Pobs_dong(i,1:2)=Pobs(11,1:2);   
        %计算车辆当前位置与障碍物的单位方向向量、速度向量
        for j = 1:N-1    
            delta(j,:) = Pi(1,1:2) - P(j,1:2);  % 用车辆点-障碍点表达斥力
            dist(j,1) = norm(delta(j,:));       % 车辆当前位置与障碍物的距离
            unitVector(j,:) = [delta(j,1)/dist(j,1), delta(j,2)/dist(j,1)]; % 斥力的单位方向向量

            delta_vector(j,:) = Pi(1,3:4) - Pobs(j,3:4); %车辆和障碍物的相对速度坐标表示法
            delta_vector_norm(j,1)=norm(delta_vector(j,:)); %相对速度的模长
            unit_Vector(j,:) = [delta_vector(j,1)/delta_vector_norm(j,1), delta_vector(j,2)/delta_vector_norm(j,1)]; % 斥力的单位方向向量

        end

        %计算车辆当前位置与目标的单位方向向量、速度向量
        delta(N,:) = P(N,1:2)-Pi(1,1:2);                            %用目标点-车辆点表达引力   
        dist(N,1) = norm(delta(N,:)); 
        unitVector(N,:)=[delta(N,1)/dist(N,1),delta(N,2)/dist(N,1)];

       %% 计算斥力 
        % 在原斥力势场函数增加目标调节因子（即车辆至目标距离），以使车辆到达目标点后斥力也为0
        for j = 1:N-1
            if dist(j,1) >= d0
                F_rep_ob(j,:) = [0,0];
            else
                % 障碍物的斥力1，方向由障碍物指向车辆
                F_rep_ob1_abs = Eta_rep_ob * (1/dist(j,1)-1/d0) * dist(N,1) / dist(j,1)^2;    %注：其中n为任意常数，经过多次仿真实验所定。和ppt上第一个斥力公式不一样，没有n次方，只有一次。     
                F_rep_ob1 = [F_rep_ob1_abs*unitVector(j,1), F_rep_ob1_abs*unitVector(j,2)];   

                % 障碍物的斥力2，方向由车辆指向目标点
                F_rep_ob2_abs = 0.5 * Eta_rep_ob * (1/dist(j,1) - 1/d0)^2;           %注：其中n为任意常数，经过多次仿真实验所定。和ppt上第二个斥力公式不一样，没有n-1次方，和原始人工势场法斥力公式一样。
                F_rep_ob2 = [F_rep_ob2_abs * unitVector(N,1), F_rep_ob2_abs * unitVector(N,2)];  

                % 改进后的障碍物合斥力计算
                F_rep_ob(j,:) = F_rep_ob1+F_rep_ob2;
                F_rep_ob(j,:) = F_rep_ob1;
            end
        end

        %%计算速度势场的斥力
        if dist(j,1)<= d0 && dist(j,1)>=0 
           F_rev_ob_abs1= Eta_rev_ob*delta_vector_norm(j,1);
           F_rev_ob1(j,:)=[ F_rev_ob_abs1*unit_Vector(j,1),  F_rev_ob_abs1*unit_Vector(j,2)];
        else  F_rev_ob1(j,:)=[0,0];
        end

        %% 计算合力和方向
        F_rep = [sum(F_rep_ob(:,1))  + F_rev_ob1(:,1),...
               sum(F_rep_ob(:,2))  + F_rev_ob1(:,2)];                                      % 所有障碍物的合斥力矢量
        F_att = [Eta_att*dist(N,1)*unitVector(N,1), Eta_att*dist(N,1)*unitVector(N,2)];    % 引力矢量
        F_sum = [F_rep(1,1)+F_att(1,1),F_rep(1,2)+F_att(1,2)];                             % 总合力矢量
        UnitVec_Fsum(i,:) = 1/norm(F_sum) * F_sum;                                         % 总合力的单位向量

        %计算车的下一步位置
        Pi(1,1:2)=Pi(1,1:2)+len_step*UnitVec_Fsum(i,:);  
        %计算动态障碍物1下一步的位置，改动态障碍物这里需要更改
        %Pobs(11,1:2)=Pobs(11,1:2)+len_step*Pobs(11,3:4);

        %plot(Pi(1)-0.5,Pi(2)-0.5, 'ro');
        rectangle('Position',[Pi(1)-0.5-0.25,Pi(2)-0.5-0.25,0.5,0.5],'Curvature',1,'FaceColor','b')   %画出当前点的位置
        pause(0);
        cla

       %判断是否到达终点
        if sqrt((Pi(1)-P(N,1))^2+(Pi(2)-P(N,2))^2) <0.9
            break
        end
    end

    %Path(i,:)=P(N,:);        %把路径向量的最后一个点赋值为目标
    pp=0;

    Path_all(Num_point+1,:)=P(N,:);

    %% 计算路径长度

    length=0;

    for i = 1:size(Path,1)-1
        length=length+norm(Path(i+1,:)-Path(i,:));
    end
    %disp(['The length =',num2str(length)]);          %从上一个起始点到子目标点或者终点之间的长度
   
    longtitude=longtitude+length;    %总长度
    longdiedai=longdiedai+diedai;
    %% 画路径

    for I = 1:m
        plot([0,n], [I, I], 'k');
        hold on
    end

    for J = 1:n
         plot([J, J], [0, m], 'k');
    end

    axis equal
    xlim([0, n]);
    ylim([0, m]);   

    % 绘制障碍物、起止点颜色块
    fill([start_node(1)-1, start_node(1), start_node(1), start_node(1)-1],...
        [start_node(2)-1, start_node(2)-1 , start_node(2), start_node(2)], 'g');

    fill([Pg(1)-1, Pg(1),Pg(1), Pg(1)-1],...
        [Pg(2)-1, Pg(2)-1 , Pg(2), Pg(2)], 'r');

    for I = 1:size(Pobs,1)-1
        temp = Pobs(I,:);
        fill([temp(1)-1,temp(1), temp(1), temp(1)-1],...
            [temp(2)-1, temp(2)-1 , temp(2), temp(2)], 'k');
    end
    %plot(moving_obs(1)-0.5,moving_obs(2)-0.5, 'ro')
    rectangle('Position',[moving_obs(1)-0.5-0.3,moving_obs(2)-0.5-0.3,0.6,0.6],'Curvature',1,'FaceColor','k')

    title('A*结合人工势场法');
    xlabel('x轴');
    ylabel('y轴');

    plot(Path_all(:,1)-0.5,Path_all(:,2)-0.5, 'r');%路径点

end

   disp(['迭代次数 =',num2str(longdiedai)]);
    disp(['总长度为 =',num2str(longtitude)]);
        time=toc;
    disp(['运行时长=',num2str(time)]);



