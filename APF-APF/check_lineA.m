function checkLine=check_lineA(line,obstaclePoint,obstacleR,obstacleNum)
checkLine=1;%默认该直线符合要求
theta1=atan2(line(2,2)-line(1,2),line(2,1)-line(1,1));
rectangleLine1=obstacleR/5;
CA=norm(line(2,:)-line(1,:));
OA=CA/2;
rectangleLine2=abs(OA*cos(theta1));
for i=1:obstacleNum
  h=pointToLine(obstaclePoint(i,:),line);%计算障碍物中心点与直线距离
  if(h>2*obstacleR)%障碍物中心点与直线距离比较大，符合要求，计算下一个障碍物点
      continue;
  else%
      A=[rectangleLine2 rectangleLine1];
%       B=[rectangleLine2 -rectangleLine1];
%       C=[-rectangleLine2 -rectangleLine1];
%       D=[-rectangleLine2 rectangleLine1];
      rectangleCenter(1)=(line(1,1)+line(2,1))/2;
      rectangleCenter(2)=(line(1,2)+line(2,2))/2;
      obstaclePoint(i,1)=obstaclePoint(i,1)-rectangleCenter(1);
      obstaclePoint(i,2)=obstaclePoint(i,2)-rectangleCenter(2);
      OP=norm(obstaclePoint(i,:));
      theta2=atan2(obstaclePoint(i,2),obstaclePoint(i,1));
      obstaclePoint(i,1)=OP*cos(theta2-theta1);
      obstaclePoint(i,2)=OP*sin(theta2-theta1);
      obstaclePoint(i,1)=abs(obstaclePoint(i,1));
      obstaclePoint(i,2)=abs(obstaclePoint(i,2));
      x=obstaclePoint(i,1)-A(1);
      y=obstaclePoint(i,2)-A(2);
      if((x>0)&&(y>0))
          AP(1)=obstaclePoint(i,1)-A(1);
          AP(2)=obstaclePoint(i,2)-A(2);
      elseif((x<0)&&(y>0))
          AP(1)=0;
          AP(2)=obstaclePoint(i,2)-A(2);
      elseif((x>0)&&(y<0))
          AP(1)=obstaclePoint(i,1)-A(1);
          AP(2)=0;
      else
          checkLine=0;
          break;
      end
      AP_length=norm(AP);
      if (AP_length>obstacleR)
          continue;
      else
          checkLine=0;
          break;
      end
  end
end

end

function h=pointToLine(point,line)
CA(1)=line(1,1)-point(1);
CA(2)=line(1,2)-point(2);%CA向量
CB(1)=line(2,1)-point(1);
CB(2)=line(2,2)-point(2);%CB向量
AB(1)=line(2,1)-line(1,1);
AB(2)=line(2,2)-line(1,2);%AB向量
a=norm(CB);
b=norm(CA);
c=norm(AB);
cosC=(a^2+b^2-c^2)/(2*a*b);%余弦定理
sinC=sqrt(1-cosC^2);
S=0.5*a*b*sinC;%计算三角形ABC面积
h=2*S/c;%计算边AB高，也就是障碍物中心点与直线距离
end