function [Fattx,Fatty]=compute_Attract(nowPoint,finalPoint,Katt,angleGoal)%输入参数为当前坐标，终点坐标，引力增益常数，力的角度
R=(nowPoint(1)-finalPoint(1))^2+(nowPoint(2)-finalPoint(2))^2;%小车当前点和终点的距离平方
r=sqrt(R);%小车当前点和终点的距离
Fattx=Katt*r*cos(angleGoal);%引力x方向值
Fatty=Katt*r*sin(angleGoal);%引力y方向值
end