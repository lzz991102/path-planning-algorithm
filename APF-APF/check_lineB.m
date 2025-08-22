function checkLine=check_lineB(line,obstaclePoint,obstacleR,obstacleNum)
%输入参数为当前坐标，Xsum是目标和障碍的坐标向量，增益常数,障碍，目标方向的角度
checkLine=1;%默认该直线符合要求
for i=1:obstacleNum
  CA(1,1)=line(1,1)-obstaclePoint(i,1);
  CA(1,2)=line(1,2)-obstaclePoint(i,2);%CA向量
  CB(1,1)=line(2,1)-obstaclePoint(i,1);
  CB(1,2)=line(2,2)-obstaclePoint(i,2);%CB向量
  AB(1,1)=line(2,1)-line(1,1);
  AB(1,2)=line(2,2)-line(1,2);%AB向量
  a=norm(CB);
  b=norm(CA);
  c=norm(AB);
  cosC=(a^2+b^2-c^2)/(2*a*b);%余弦定理
  sinC=sqrt(1-cosC^2);
  S=0.5*a*b*sinC;%计算三角形ABC面积
  h=2*S/c;%计算边AB高，也就是障碍物中心点与直线距离
  if(h>2*obstacleR)%障碍物中心点与直线距离比较大，符合要求，计算下一个障碍物点
      continue;
  else%障碍物中心点与直线距离比较小，不符合要求
      CACB=CA(1,1)*CB(1,1)+CA(1,2)*CB(1,2);%计算向量CA与向量CB积
      if(CACB>0)
          continue;%向量夹角为锐角
      else
          checkLine=0;%向量夹角为直角或者钝角，此时不符合要求，后面的障碍物点也不用计算了
          break;
      end
  end
end

end