function obs_flag = obs_cal(parent_node, child_node, obs)
%OBS_CAL 此处显示有关此函数的摘要
%   此处显示详细说明

obs_flag=1;
X=(parent_node(1)+child_node(1))/2;
Y=(parent_node(2)+child_node(2))/2;
for index=1:length(obs(:,1))
   dis=(X-obs(index,1))^2+(Y-obs(index,2))^2;
   if dis==0.25
      obs_flag=0; 
   end
end



end

