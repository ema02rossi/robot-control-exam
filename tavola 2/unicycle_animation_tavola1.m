%% ----- Animated plot ----- %%
close all

dt  =  0.01;

% Create a blank figure
f = figure;
f.WindowState = 'maximized';

% Getting Vectors from Sim
q = out.q.Data;
q_d = out.q_d.Data;
tout = out.tout;

% resampling data at dt
time  =  0 : dt : tout(end);
disp(size(time));
disp(size(tout));
q_pp  =  zeros(size(q,1),size(time,2));
disp('size q_pp is ');
disp(size(q_pp));
traj_pp  =  zeros(size(q_d,1),size(time,2));
disp(size(traj_pp));
for i  =  1 : size(time,2)
    [d, ix]  =  min(abs(tout-time(i)));
    q_pp(:,i)  =  q(:, ix);
    traj_pp(:,i) = q_d(:,ix);
end

% unicycle motion
hold on
axis equal
axis ([-5 5 -5 5])
grid on
title('unicycle motion')

% unicycles
rho = 0.3;
% Follower
R_l(1) = plot(q_pp(1,1), q_pp(2,1),'LineStyle', '-', 'Color',[0.2 .7 .5],'LineWidth',4);
R_r(1) = rectangle('Position',[q_pp(1,1)-rho/2, q_pp(2,1)-rho/2, rho, rho],'Curvature',[1,1],'EdgeColor','g','LineWidth',5);
R_r(2) = line([q_pp(1,1);rho*cos(q_pp(3,1)) + q_pp(1,1)],[q_pp(2,1);rho*sin(q_pp(3,1))+q_pp(2,1)],'LineStyle','-','Color','g','LineWidth',5);

Path = line([-100, 100],[0,0],'LineStyle','-','Color','r','LineWidth',3);

for i=1:1:size(q_pp,2)
    
    % delete previous plots
    cla;

    Path = line([-100, 100],[0,0],'LineStyle','--','Color','g','LineWidth',3);

    % follower
    R_l(1) = plot(q_pp(1,1:i), q_pp(2,1:i),'LineStyle', '-', 'Color',[0.2 .7 .5],'LineWidth',4);
    R_r(1) = rectangle('Position',[q_pp(1,i)-rho/2, q_pp(2,i)-rho/2, rho, rho],'Curvature',[1,1],'EdgeColor','b','LineWidth',5);
    R_r(2) = line([q_pp(1,i);rho*cos(q_pp(3,i)) + q_pp(1,i)],[q_pp(2,i);rho*sin(q_pp(3,i))+q_pp(2,i)],'LineStyle','-','Color','b','LineWidth',5);
    
    % Update axes to follow the robot
    axis([q_pp(1,i)-2 q_pp(1,i)+2 q_pp(2,i)-2 q_pp(2,i)+2]);
    
    drawnow
    pause(dt)
    
end