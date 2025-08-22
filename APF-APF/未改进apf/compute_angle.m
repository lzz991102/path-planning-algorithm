function angle=compute_angle(nowPoint,finalPoint,obstaclePoint,obstacleNum)
%函数输入为当前点坐标，终点坐标、障碍物坐标，障碍物个数
x=finalPoint(1)-nowPoint(1);
y=finalPoint(2)-nowPoint(2);
angle(1)=atan2(y,x);%保存每个角度在angle向量里面，第一个元素是与目标的角度，后面都是与障碍的角度
for i=1:obstacleNum%n是障碍数目
    x=obstaclePoint(i,1)-nowPoint(1);
    y=obstaclePoint(i,2)-nowPoint(2);
    angle(i+1)=atan2(y,x);%保存每个角度在angle向量里面，第一个元素是与目标的角度，后面都是与障碍的角度
end
end
