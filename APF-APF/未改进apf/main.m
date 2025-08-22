%未改进APF
clc
clear all
close all
figure(1);
axis([0 10 0 10]);
set(gca,'xtick',0:1:10);
set(gca,'ytick',0:1:10);
obstacleR=0.2;
grid on;
hold on;
%初始化车的参数
startPoint=[0,0];%起点位置
finalPoint=[7,7];%终点
Katt=28;%计算引力需要的引力增益系数
Krep=15;%计算斥力的斥力增益系数
influenceDistance=2;%障碍影响距离，当障碍和车的距离大于这个距离时，斥力为0，即不受该障碍的影响。
stepSize=0.1;%步长
purposeDistance=stepSize;%当小车与障碍物距离小于purposeDistance时，认为小车到达终点
counter=154;%循环迭代次数，若超过这个次数还没有到达目标点，则跳出循环，宣布失败
%如果不能实现预期目标，可能也与初始的增益系数设置的不合适有关。
%给出障碍和目标信息
% obstaclePoint=[3 3;4 4;5 5;8 8;2 6;6 2;3 5;5 3;7 4;4 7;8 9;9 8;5 7;7 4];%这个向量是n*2维，n为障碍物个数


obstaclePoint=[2 1.5;7.5 7.5;8 7;7 8;3.5 4];%这是五个障碍物的图

%obstaclePoint=[2 1;2 2;2 3;2 4;5 5;6 5;5 6;6 6;8 5;9 5;8 6;9 6;5 2;6 2;7 2;6 8;7 8;4 7; 7 4;8 7];%这是n个障碍物的图


% obstaclePoint=[3 3;4 4;5 5;8 8;2 6;6 2;3 5;5 3;7 4;4 7;8 9;9 8;5 7;7 4];
obstacleNum=size(obstaclePoint,1);%障碍个数
nowPoint=startPoint;%循环初始，将车的起始坐标赋给nowPoint
length=0;
%***************初始化结束，开始主体循环******************
for j=1:counter %循环开始
    goalPoint(j,1)=nowPoint(1); %goalPoint是保存车走过的每个点的坐标，刚开始先将起点放进该向量。
    goalPoint(j,2)=nowPoint(2);
    %调用计算角度模块
    angle=compute_angle(nowPoint,finalPoint,obstaclePoint,obstacleNum);%angle是计算出来的车和目标、障碍之间的夹角，在（-pi，pi）之间

    %调用计算引力模块
    angleGoal=angle(1);%angle(1)是车和目标之间的角度，目标对车是引力。
    [Fattx,Fatty]=compute_Attract(nowPoint,finalPoint,Katt,angleGoal); %计算出目标对车的引力在x,y方向length的两个分量值。

    %调用计算斥力模块
    [Frepx,Frepy]=compute_repulsion(nowPoint,obstaclePoint,finalPoint,Krep,angle,obstacleNum,influenceDistance);%计算出斥力在x,y方向的分量数组。
    %计算合力和方向,把斥力的所有分量相加，引力所有分量相加。
    Fsumx=Fattx+Frepx;%x方向的合力
    Fsumy=Fatty+Frepy;%y方向的合力
    angleNextStep(j)=atan2(Fsumy,Fsumx);%合力与x轴方向的夹角向量
     nextPoint(1)=nowPoint(1)+stepSize*cos(angleNextStep(j));%在此力下，小车的前进方向已经确定，只需加上一个步长即可
     nextPoint(2)=nowPoint(2)+stepSize*sin(angleNextStep(j));  
    nowPoint=nextPoint;%保存车的每一个位置在向量中
    nextGoal(j)=sqrt((nextPoint(1)-finalPoint(1))^2+((nextPoint(2)-finalPoint(2))^2));%计算点nextPoint与终点的距离
    length=length+nextGoal(j)
    if (nextGoal(j)<0.1*purposeDistance) %判断小车是否到达终点点
        break;
    end%如果不符合if的条件，说明还没有到达终点点，重新返回循环，继续执行。

%大循环结束

goalPoint(j+1,1)=nowPoint(1);%把最后一个点赋值为目标点
goalPoint(j+1,2)=nowPoint(2);

%***********************************画出障碍，终点，起点，途中经过的每一个点*************************
 for i=1:obstacleNum%矩阵的行数
     r = obstacleR; 
theta = 0:pi/20:2*pi;
x = r * cos(theta) + obstaclePoint(i,1); 
    y = r  *sin(theta) + obstaclePoint(i,2);
    fill(x,y,'-k');
    set(gca,'xtick',0:1:15);
    set(gca,'ytick',0:1:15);
    grid on;
    hold on; 
%plot(obstaclePoint(i,1),obstaclePoint(i,2),'or');
     %rectangle('Position',[obstaclePoint(i,1),obstaclePoint(i,2),0.6,0.6],'Curvature',[1,1],'FaceColor','k');
  end%先画出一个矩形，然后进行曲率都为1的圆弧化，填填色
   plot(finalPoint(1),finalPoint(2),'or',startPoint(1),startPoint(2),'og',goalPoint(:,1),goalPoint(:,2),'.-b');
%    plot(startPoint(1),startPoint(2),'hg');
%    plot(finalPoint(1),finalPoint(2),'hr');
%    plot(goalPoint(:,1),goalPoint(:,2),'.-b');
   drawnow;
end


nrows = 1500;
ncols = 1500;
obstacle = false(nrows, ncols);
[x, y] = meshgrid (1:ncols, 1:nrows);
%% Generate some obstacle5 6;6 4;4 10;2 6;9 10;10 8;9.5 6
% t = ((x - 500).^2 + (y - 600).^2) < 50^2;
% obstacle(t) = true;
% t = ((x - 600).^2 + (y - 600).^2) < 100^2;
% obstacle(t) = true;
% t = ((x - 400).^2 + (y - 1000).^2) < 50^2;
% obstacle(t) = true;
% t = ((x - 200).^2 + (y - 600).^2) < 100^2;
% obstacle(t) = true;
% t = ((x - 200).^2 + (y - 50).^2) < 50^2;
% obstacle(t) = true;
% t = ((x - 900).^2 + (y - 1000).^2) < 100^2;
% obstacle(t) = true;
% t = ((x - 1000).^2 + (y - 800).^2) < 50^2;
% obstacle(t) = true;
% t = ((x - 950).^2 + (y - 300).^2) < 100^2;
% obstacle(t) = true;
t = ((x - 500).^2 + (y - 600).^2) < 50^2;
obstacle(t) = true;
t = ((x - 600).^2 + (y - 850).^2) < 50^2;
obstacle(t) = true;
t = ((x - 200).^2 + (y - 300).^2) < 50^2;
obstacle(t) = true;
t = ((x - 700).^2 + (y - 700).^2) < 50^2;
obstacle(t) = true;
t = ((x - 1000).^2 + (y - 950).^2) < 50^2;
obstacle(t) = true;
t = ((x - 900).^2 + (y - 500).^2) < 50^2;
obstacle(t) = true;
t = ((x - 400).^2 + (y - 700).^2) < 50^2;
obstacle(t) = true;
%% Compute distance transform
d = bwdist(obstacle);
% Rescale and transform distances
d2 = (d/100) + 1;
d0 = 20;
nu = 2800;
repulsive =0.5*nu*((1./d2 - 1/d0).^2);
repulsive (d2 > d0) = 0;
%% Display repulsive potential
figure;
m = mesh (repulsive);
m.FaceLighting = 'phong';
%axis equal;
title ('Repulsive Potential');
%% Compute attractive force
goal = [1000, 1000];
xi =15;
attractive = 0.00005*xi * ( (x - goal(1)).^2 + (y - goal(2)).^2 );
%%
figure;
m = mesh (attractive);
m.FaceLighting = 'phong';
axis equal;
title ('Attractive Potential');
f = attractive + repulsive;
figure;
m = mesh (f);
m.FaceLighting = 'phong';
%axis equal;
title ('Total Potential');

 
