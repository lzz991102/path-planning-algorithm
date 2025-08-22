%% 创建栅格地图，交互程序
%% 输入地图大小，点击鼠标生成障碍物
%创建地图大小为X*Y
MAX_X=20; %地图行数
MAX_Y=20; %地图列数
%Objects in each coordinate
MAP=(ones(MAX_X,MAX_Y)); % 地图矩阵

imshow(MAP,'InitialMagnification','fit') 
[mm,nn,~] = size(MAP); %获取图像的大小
x = 0.5:1:nn+1; %假设水平分成8格
y = 0.5:1:mm+1; %假设垂直分成8格
M = meshgrid(x,y); %产生网格
N = meshgrid(y,x);  %产生网格
hold on
plot(x,N,'b'); %画出水平横线
plot(M,y,'b'); %画出垂直竖线
pause(1);
h=msgbox('利用鼠标左键定义障碍物位置，定义完成后右键定义最后一个障碍物结束定义');
  xlabel('利用鼠标左键定义障碍物位置，定义完成后右键定义最后一个障碍物结束定义','Color','blue');
uiwait(h,10);
if ishandle(h) == 1
    delete(h);
end
but = 1;
while but == 1
    [xval,yval,but] = ginput(1);
    xval=floor(xval + 0.5);
    yval=floor(yval + 0.5);
    MAP(yval,xval)=0;%设置障碍物
    imshow(MAP,'InitialMagnification','fit')
    plot(x,N,'b'); %画出水平横线
    plot(M,y,'b'); %画出垂直竖线
end
hold off;
figure
imshow(MAP,'InitialMagnification','fit') 
title('最终地图')
save('MAP.mat','MAP')
 