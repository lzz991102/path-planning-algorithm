function Urep=compute_repField(currentPoint,obstaclePoint,finalPoint,Krep,obstacleNum,influenceDistance)
%输入参数为当前点坐标，障碍物坐标，斥力场增益常数，障碍物个数，影响距离，势场函数的指数
for i=1:obstacleNum
    b=0.9;
    Robstacle=norm(currentPoint-obstaclePoint(i,:));     %当前点与障碍物距离
    Rgoal=norm(currentPoint-finalPoint);
    if Robstacle<influenceDistance
        sumU(i)=0.5*Krep*((1/Robstacle-1/influenceDistance)^2)*Rgoal^b;%斥力场势场函数
    else
        sumU(i)=0;
    end  
end
Urep=sum(sumU);%所有障碍物斥力场的和
end