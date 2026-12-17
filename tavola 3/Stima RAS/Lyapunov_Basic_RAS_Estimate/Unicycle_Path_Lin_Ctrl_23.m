function xdot = Unicycle_Path_Lin_Ctrl(t,in)

y=in(1); % This is y
theta=in(2); % This is theta
bar_v=1; % Forward velocity
k2=1; k3=1; % Lin control gains
omega = -k2*y-k3*theta; 
y_dot= bar_v * sin(theta);
theta_dot = omega;
xdot(1,1) = y_dot;
xdot(2,1) = theta_dot;