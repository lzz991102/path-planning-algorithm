%改进APF后
clc
clear all
close all
area = [0 10 0 10];% 模拟区域范围 [xmin xmax ymin ymax]
%axis = [0 14 0 14];
tic;%计算程序运行时间
startPoint=[0 0];%起点位置
finalPoint=[7 7];%目标位置
Katt=28;%计算引力需要的增益系数
Krep=15;%计算斥力的增益系数
obstacleR=0.2;%障碍物半径
influenceDistance=200;%障碍影响距离，当障碍和车的距离大于这个距离时，斥力为0，即不受该障碍的影响
stepSize=0.1;%步长
purposeDistance=stepSize;%当小车与目标点距离小于该值时，即认为到达目标
counter=1000;%循环迭代次数
%如果不能实现预期目标，可能也与初始的增益系数，influenceDistance设置的不合适有关
%obstaclePoint1=[5.5 6;6 5.5;5 6.5;4.5 6.5;6 5;6 4.5;4 6];%这个向量是n*2维，即n个障碍物
obstaclePoint1=[7 6;7 7;7 8;7 5;7 4;6 4;6 8];
 obstaclePoint2=[0 2;2 4;2 5;4 2;5 4;5 6;5 9;8 8;7 9;4 6];%这个向量是n*2维，即n个障碍物
 obstaclePoint3=[1 2;3 3;4 4;5 5;8 8;2 6;6 2;3 5;5 3;7 4;4 7;8 9;9 12;5 7];%这个向量是n*2维，即n个障碍物
 obstaclePoint4=[2 1;2 2;2 3;2 4;5 5;6 5;5 6;6 6;8 5;9 5;8 6;9 6;5 2;6 2;7 2;6 8;7 8;4 7; 7 4;8 7];%这个向量是n*2维，即n个障碍物
 obstaclePoint5=[7 6;7 7;7 8;7 5;7 4;6 4;6 8;];
 obstaclePoint6 = [3 3;4 4;5 5;8 8;2 6;6 2;3 5;5 3;7 4;4 7;8 9;9 8;5 7;7 4];
 obstaclePoint7=[2 1.5;7.5 7.5;8 7;7 8;3.5 4];

 
obstaclePoint8=[8 3;13 3;17 3;18 3;19 3;3 4;8 4;13 4;19 4;1 5;2 5;3 5;8 5;9 5;10 5;11 5;12 5;13 5;16 5;17 5;19 5;20 5;16 6;17 6;16 7;8 8;12 8;16 8;5 9;6 9;4 9;7 9;12 9;13 9;18 9;4 10;5 10;10 10;11 10;12 10;18 10;6 12;13 12;15 12;5 13;6 13;7 13;3 14;18 14;3 15;12 15;17 15;2 16;3 16;11 16;12 16;13 16;17 16;4 17;6 17;7 17;16 17;18 17;4 18;5 18;6 18;8 18;3 19;7 19];


obstaclePoint=obstaclePoint7;
obstacleNum=size(obstaclePoint,1);%障碍个数
currentPoint=startPoint;%循环初始，将车的起始坐标赋给currentPoint
goalPoint(1,:)=currentPoint;%goalPoint是保存车走过的每个点的坐标，刚开始先将起点放进该向量
%*****************以下是画出障碍物****************

r = obstacleR; 
theta = 0:pi/20:2*pi;
for id=1:length(obstaclePoint(:,1))
    x = r * cos(theta) + obstaclePoint(id,1); 
    y = r  *sin(theta) + obstaclePoint(id,2);
   axis(area);
    fill(x,y,'-k');
    set(gca,'xtick',0:1:20);
    set(gca,'ytick',0:1:20);
    grid on;
    hold on; 
end
%*****************以下是参数初始化**********************
constT=10;%T值
a=0.99;
IfTrappedcounter=0;
IfTrappedcounterWhile=0;
IfTrappedcounterWhile2=0;
IfTrappedcounterWhile3=0;
%***************初始化结束，开始主体循环******************
j=1;
diedai=0;
while(j<counter) %循环开始
    %调用计算角度模块
    diedai=diedai+1;
    angle=compute_angle(currentPoint,finalPoint,obstaclePoint,obstacleNum);%angle是计算出来的车和障碍，和目标之间的与X轴之间的夹角，统一规定角度为逆时针方向，用这个模块可以计算出来。
    %调用计算引力模块
    angleGoal=angle(1);%angle（1）是车和目标之间的角度，目标对车是引力
    [Fattx,Fatty]=compute_Attract(currentPoint,finalPoint,Katt,angleGoal); %计算出目标对车的引力在x,y方向的两个分量值。
    [Frepx,Frepy]=compute_repulsion(currentPoint,obstaclePoint,finalPoint,Krep,angle,obstacleNum,influenceDistance);%计算出斥力在x,y方向的分量数组。
    Fsumx=Fattx+Frepx;%x方向的合力
    Fsumy=Fatty+Frepy;%y方向的合力
    angleNextStep=atan2(Fsumy,Fsumx);%合力与x轴方向的夹角向量

    %以下是模拟退火循环
    if(j>2)%判断是否进入局部最优
        ifTrapped(j)=norm(goalPoint(j,:)-goalPoint(j-2,:));
    end
    
    if(((j>2)&&(ifTrapped(j)<0.01))||((Fsumx==0)&&(Fsumy==0)))%第j步与第j-2步距离过近或者合力为0，则认为进入了局部最优值
        T=constT;%每次都重置T
        IfTrappedcounter=IfTrappedcounter+1;
        jTrapped=j;%用于记录进入局部最优点的位置，便于后面判断是否跳出了局部最优值
        
%         UattTrapped=compute_attField(goalPoint(jTrapped,:),finalPoint,Katt,influenceDistance);%计算前一个点的引力势场
%         UrepTrapped=compute_repField(goalPoint(jTrapped,:),obstaclePoint,Krep,obstacleNum,influenceDistance);%计算前一个点的斥力势场
%         UTrapped=UattTrapped+UrepTrapped;%前一个点总势场
        
        while(1)%进入模拟退火循环
            ifObtained=0;%用于判断是否获得符合条件的随机点
            ifCollided=0;%用于判断是否与障碍物相撞
            IfTrappedcounterWhile=IfTrappedcounterWhile+1;
            randomAngle=2*pi*rand(1);%产生一个随机角度
            randomPoint(1)=currentPoint(1)+stepSize*3*cos(randomAngle);
            randomPoint(2)=currentPoint(2)+stepSize*3*sin(randomAngle);%由随机角度计算出随机点
            %以下为判断随机点是否碰到障碍物
            for i=1:obstacleNum
                randomObstacle=norm(randomPoint-obstaclePoint(i,:));
                if (randomObstacle<=obstacleR+stepSize)
                    ifCollided=1;
                    break;
                end
            end
            if (ifCollided==1)%此时若撞到障碍物，则重新产生一个随机点
                IfTrappedcounterWhile=IfTrappedcounterWhile-1;
                continue;
            end
            Uattbefore=compute_attField(currentPoint,finalPoint,Katt,influenceDistance);%计算前一个点的引力势场
            Urepbefore=compute_repField(currentPoint,obstaclePoint,finalPoint,Krep,obstacleNum,influenceDistance);%计算前一个点的斥力势场
            Uattrandom=compute_attField(randomPoint,finalPoint,Katt,influenceDistance);%计算随机点的引力势场
            Ureprandom=compute_repField(randomPoint,obstaclePoint,finalPoint,Krep,obstacleNum,influenceDistance);%计算随机点的斥力势场
            Ubefore=-Urepbefore+Uattbefore;%前一个点总势场
            Urandom=-Ureprandom+Uattrandom;%随机点总势场
            Udeerta(IfTrappedcounterWhile)=Urandom-Ubefore;
            if (Udeerta(IfTrappedcounterWhile)<=0)     %如果势场减小，则将随机点做为下一个目标点
                IfTrappedcounterWhile2=IfTrappedcounterWhile2+1;
                nextPoint=randomPoint;
                ifObtained=1;%获得符合的随机点
            else
                IfTrappedcounterWhile3=IfTrappedcounterWhile3+1;
                T=T*a;
                p(IfTrappedcounter)=exp(-Udeerta(IfTrappedcounterWhile)/T);
                randomP(IfTrappedcounter)=rand(1);%产生随机数
                if(p(IfTrappedcounter)>randomP(IfTrappedcounter))
                    nextPoint=randomPoint;
                    ifObtained=1;
                end
            end
            if(ifObtained==1)%判断是否获得满足条件的随机点
                j=j+1;           
                currentPoint=nextPoint;                 
                goalPoint(j,:)=currentPoint;%把最后一个点赋值为目标
                %**************画出目标点、起点、路径点,模拟退火法的点*******************
                plot(finalPoint(1),finalPoint(1,2),'hg',startPoint(1),startPoint(2),'hg',goalPoint(j-1:j,1),goalPoint(j-1:j,2),'.-g');
                drawnow;                
            end
            
%             if(Urandom<UTrapped)
%                 break;%
%             end
            
            runDistance=norm(goalPoint(j,:)-goalPoint(jTrapped,:));%计算与进入局部最优点的距离
            if(runDistance>(stepSize*5))
                break;%若距离大于5个步长，则认为跳出了局部最优
            end
        end
    else%若没有进入局部最优
         nextPoint(1)=currentPoint(1)+stepSize*cos(angleNextStep);
         nextPoint(2)=currentPoint(2)+stepSize*sin(angleNextStep); 
         currentPoint=nextPoint;
         j=j+1;
         goalPoint(j,:)=currentPoint;%把产生的点赋值为目标
         %**************画出目标点、起点、路径点*******************
         plot(finalPoint(1),finalPoint(1,2),'hg',startPoint(1),startPoint(2),'hg',goalPoint(j-1:j,1),goalPoint(j-1:j,2),'.-r');
         drawnow;
    end
    
    nextGoal(j)=norm(currentPoint-finalPoint);%计算当前点与目标点距离
    if (nextGoal(j)<purposeDistance) %距离小于给定值，则认为到达目标点
        break;
    end%如果不符合if的条件，重新返回循环，继续执行。
       
end%大循环结束
 r=norm(finalPoint-currentPoint);%当前点和目标的距离
% if(r<=influenceDistance)
    Uatt=0.5*Katt*r*r;        %引力场势场函数
% else
%     Uatt=influenceDistance*Katt*r;        %引力场势场函数
% end
toc;
disp(['迭代次数 =',num2str(diedai)]);
%%
nrows = 1500;
ncols = 1500;
obstacle = false(nrows, ncols);
[x, y] = meshgrid (1:ncols, 1:nrows);
%% Generate some obstacle5 6;6 4;4 10;2 6;9 10;10 8;9.5 6
t = ((x - 300).^2 + (y - 300).^2) < 50^2;
obstacle(t) = true;
t = ((x - 400).^2 + (y - 400).^2) < 50^2;
obstacle(t) = true;
t = ((x - 500).^2 + (y - 500).^2) < 50^2;
obstacle(t) = true;
t = ((x - 800).^2 + (y - 800).^2) < 50^2;
obstacle(t) = true;
t = ((x - 200).^2 + (y - 600).^2) < 50^2;
obstacle(t) = true;
t = ((x - 600).^2 + (y - 200).^2) < 50^2;
obstacle(t) = true;
t = ((x - 300).^2 + (y - 500).^2) < 50^2;
obstacle(t) = true;
t = ((x - 500).^2 + (y - 300).^2) < 50^2;
obstacle(t) = true;
t = ((x - 700).^2 + (y - 400).^2) < 50^2;
obstacle(t) = true;
t = ((x - 400).^2 + (y - 700).^2) < 50^2;
obstacle(t) = true;
t = ((x - 800).^2 + (y - 900).^2) < 50^2;
obstacle(t) = true;
t = ((x - 900).^2 + (y - 800).^2) < 50^2;
obstacle(t) = true;
t = ((x - 500).^2 + (y - 700).^2) < 50^2;
obstacle(t) = true;
t = ((x - 700).^2 + (y - 400).^2) < 50^2;
obstacle(t) = true;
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





