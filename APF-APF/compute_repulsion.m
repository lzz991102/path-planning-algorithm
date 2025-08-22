function [Frepx,Frepy]=compute_repulsion(currentPoint,obstaclePoint,finalPoint,Krep,angle,obstacleNum,influenceDistance)
%输入参数为当前坐标，Xsum是目标和障碍的坐标向量，增益常数,障碍，目标方向的角度
b=0.9;
for i=1:obstacleNum
     C=sqrt((currentPoint(1)-finalPoint(1))^2+(currentPoint(2)-finalPoint(2))^2);
    currentObstacle=norm(currentPoint-obstaclePoint(i,:));%路径点和障碍的距离保存在数组rrei中
    if currentObstacle>influenceDistance%如果每个障碍和路径的距离大于障碍影响距离，斥力令为0
        Yrepx(i)=0;
        Yrepy(i)=0;     
    else
%         Y1=-Krep*(1/currentObstacle-1/influenceDistance)*(1/(currentObstacle*currentObstacle));%分解的Fre1向量
%         Yrepx(i)=Y1*cos(angle(i+1));%障碍物的点从初始化点中第二个记起
%         Yrepy(i)=Y1*sin(angle(i+1));
    Y1=-Krep*(1/currentObstacle-1/influenceDistance)*(1/currentObstacle)^2*(C)^b;
    Y2=(b/2)*Krep*(1/currentObstacle-1/influenceDistance)^2*(C)^(b-1);
    Yrepx(i)=Y1*cos(angle(i+1))+Y2*cos(angle(1));
    Yrepy(i)=Y1*sin(angle(i+1))+Y2*sin(angle(1));
    end
end
    Frepx=sum(Yrepx);%叠加斥力的分量
    Frepy=sum(Yrepy);
end
% function [Frep1x,Frep1y,Frep2x,Frep2y]=compute_repulsion(nowPoint,initPoint,Krep,angleGoal,angle,obstacleNum,influenceDistance,n)
% %输入参数为当前坐标，Xsum是目标和障碍的坐标向量，增益常数,障碍，目标方向的角度
% nowGoalSquare=(nowPoint(1)-initPoint(1,1))^2+(nowPoint(2)-initPoint(1,2))^2;%路径点和目标的距离平方
% nowGoal=sqrt(nowGoalSquare);%路径点和目标的距离
% for i=1:obstacleNum
%     nowObstacleSquare=(nowPoint(1)-initPoint(i+1,1))^2+(nowPoint(2)-initPoint(i+1,2))^2;%路径点和障碍的距离平方
%     nowObstacle=sqrt(nowObstacleSquare);%路径点和障碍的距离保存在数组rrei中
%     if nowObstacle>influenceDistance%如果每个障碍和路径的距离大于障碍影响距离，斥力令为0
%         Yrep1x(i)=0;
%         Yrep1y(i)=0;
%         Yrep2x(i)=0;
%         Yrep2y(i)=0;     
%     else
%         Y1=-Krep*(1/nowObstacle-1/influenceDistance)*(1/nowObstacleSquare)*(nowGoal^n);%分解的Fre1向量
%         Y2=0.5*n*Krep*((1/nowObstacle-1/influenceDistance)^2)*(nowGoal^(n-1));%分解的Fre2向量
%         Yrep1x(i)=Y1*cos(angle(i+1));%障碍物的点从初始化点中第二个记起
%         Yrep1y(i)=Y1*sin(angle(i+1));
%         Yrep2x(i)=Y2*cos(angleGoal);%当前点与目标点的角度
%         Yrep2y(i)=Y2*sin(angleGoal);
% %     else
% %         Y1=-Krep*(1/nowObstacle-1/influenceDistance)*1/nowObstacleSquare*nowGoalSquare;%分解的Fre1向量
% %         Y2=0.5*n*Krep*((1/nowObstacle-1/influenceDistance)^2)*nowGoal;%分解的Fre2向量
% %         Yrep1x(i)=Y1*cos(angle(i+1));
% %         Yrep1y(i)=Y1*sin(angle(i+1));
% %         Yrep2x(i)=Y2*cos(angleGoal);
% %         Yrep2y(i)=Y2*sin(angleGoal);
%     end%判断距离是否在障碍影响范围内
% end
%     Frep1x=sum(Yrep1x);%叠加斥力的分量
%     Frep1y=sum(Yrep1y);
%     Frep2x=sum(Yrep2x);
%     Frep2y=sum(Yrep2y);
% end