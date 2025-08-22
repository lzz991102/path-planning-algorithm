function angle=compute_angle(currentPoint,finalPoint,obstaclePoint,obstacleNum)%Y是引力，斥力与x轴的角度向量,X是起点坐标，Xsum是目标和障碍的坐标向量,是(n+1)*2矩阵
x=finalPoint(1)-currentPoint(1);
y=finalPoint(2)-currentPoint(2);
angle(1)=atan2(y,x);%保存每个角度在Y向量里面，第一个元素是与目标的角度，后面都是与障碍的角度
for i=1:obstacleNum%n是障碍数目
    x=obstaclePoint(i,1)-currentPoint(1);
    y=obstaclePoint(i,2)-currentPoint(2);
    angle(i+1)=atan2(y,x);%保存每个角度在Y向量里面，第一个元素是与目标的角度，后面都是与障碍的角度
end


