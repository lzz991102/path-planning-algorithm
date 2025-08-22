function Uatt=compute_attField(currentPoint,finalPoint,Katt,influenceDistance)%输入参数为当前点坐标，目标坐标，引力场增益常数
r=norm(finalPoint-currentPoint);%当前点和目标的距离
% if(r<=influenceDistance)
    Uatt=0.5*Katt*r*r;        %引力场势场函数
% else
%     Uatt=influenceDistance*Katt*r;        %引力场势场函数
% end

