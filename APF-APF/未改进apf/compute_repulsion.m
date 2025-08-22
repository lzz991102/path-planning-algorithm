function [Frepx,Frepy]=compute_repulsion(nowPoint,obstaclePoint,finalPoint,Krep,angle,obstacleNum,influenceDistance)
%输入参数为当前坐标，障碍物坐标，终点，斥力增益常数,障碍物个数，方向角度，障碍物个数，障碍物距离
a=0.9;
for i=1:obstacleNum%遍历障碍物
    R=sqrt((nowPoint(1)-finalPoint(1))^2+(nowPoint(2)-finalPoint(2))^2);
    nowObstacleSquare=(nowPoint(1)-obstaclePoint(i,1))^2+(nowPoint(2)-obstaclePoint(i,2))^2;%当前点和障碍的距离平方
    nowObstacle=sqrt(nowObstacleSquare);%当前点和障碍的距离
    if nowObstacle>influenceDistance%如果每个障碍和当前点的距离大于障碍影响距离，斥力令为0
        Yrepx(i)=0;
        Yrepy(i)=0;     
    else
        %%%%%%%%%%%%%%%%%%%改进前%%%%%%%%%%%%%%%%%%%%%%
        Y1=-Krep*(1/nowObstacle-1/influenceDistance)*(1/nowObstacleSquare);%障碍物对小车的斥力，加负号是因为斥力与引力方向相反
        Yrepx(i)=Y1*cos(angle(i+1));%斥力x方向大小
        Yrepy(i)=Y1*sin(angle(i+1));
%%%%%%%%%%%%%%%%%%%%%%%改进后%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%     Y1=-Krep*(1/nowObstacle-1/influenceDistance)*(1/nowObstacleSquare)*(R)^a;%LI
%     Y2=(a/2)*Krep*(1/nowObstacle-1/influenceDistance)^2*(R)^(a-1);
%     Yrepx(i)=Y1*cos(angle(i+1))+Y2*cos(angle(1));
%     Yrepy(i)=Y1*sin(angle(i+1))+Y2*sin(angle(1));
    end
end
    Frepx=sum(Yrepx);%叠加斥力的分量
    Frepy=sum(Yrepy);
