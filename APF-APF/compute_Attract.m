function [Fattx,Fatty]=compute_Attract(currentPoint,finalPoint,Katt,angleGoal)
%输入参数为当前坐标，目标坐标，引力增益常数，力的角度，影响距离
R=(currentPoint(1)-finalPoint(1))^2+(currentPoint(2)-finalPoint(2))^2;%小车当前点和终点的距离平方
r=sqrt(R);%小车当前点和终点的距离
Fattx=Katt*r*cos(angleGoal);%引力x方向值
Fatty=Katt*r*sin(angleGoal);%引力y方向值

% r=norm(currentPoint-finalPoint);%路径点和目标的距离
% if(r<=influenceDistance)
%     Fattx=Katt*r*cos(angleGoal);%angle=Y(1)
%     Fatty=Katt*r*sin(angleGoal);
% else
% %     Fattx=Katt*r*cos(angleGoal);%angle=Y(1)
% %     Fatty=Katt*r*sin(angleGoal);
%     Fattx=influenceDistance*Katt*cos(angleGoal);%angle=Y(1)
%     Fatty=influenceDistance*Katt*sin(angleGoal);
% end

end