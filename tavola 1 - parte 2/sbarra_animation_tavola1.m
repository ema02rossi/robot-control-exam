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
q_pp  =  zeros(size(q,1),size(time,2));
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
l = 0.1;
% Follower
R_r(1) = rectangle('Position',[-1 -1 2 2],'FaceColor','none','EdgeColor','red');
R_r(2) = rectangle('Position',[-l/2 -l/2 l 5*l0],'FaceColor','none','EdgeColor','red');


for i=1:1:size(q_pp,2)
    
    % delete previous plots
    cla;


    % follower

    % %disegna un cerchio
    % fill(0 + 0.5*cos(linspace(0,2*pi,100)), -1.5 + 0.5*sin(linspace(0,2*pi,100)), 'b','EdgeColor','none');




    %disegna rettangolo unicilo
    R_r(1) = rectangle('Position',[-1 -1 2 2],'FaceColor','none','EdgeColor','red');
    
    %disegna rettangolo sbarra
    alpha = q_pp(4,i);   % angolo di rotazione
    
    disp('la dimensione di alpha è');
    disp(alpha);
    disp(size(q_pp));

    X = [-l/2,  l/2,  l/2,  -l/2];
    Y = [-l/2,  -l/2,  5*l0 - l/2,  5*l0 - l/2];
    
    Xrot =  X*cos(alpha) + Y*sin(alpha);
    Yrot = -X*sin(alpha) + Y*cos(alpha);

    R_r(2) = line([Xrot(1) Xrot(2) Xrot(3) Xrot(4) Xrot(1)],[Yrot(1) Yrot(2) Yrot(3) Yrot(4) Yrot(1)],'LineStyle','-','Color','b','LineWidth',0.5);
    


    drawnow
    pause(dt)
    
end