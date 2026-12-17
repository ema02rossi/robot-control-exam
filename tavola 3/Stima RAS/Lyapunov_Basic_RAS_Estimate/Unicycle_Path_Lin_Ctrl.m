function xdot = Unicycle_Path_Lin_Ctrl(in)

y=in(1); % This is y
theta=in(2); % This is theta
bar_v=1; % Forward velocity
k2=1; k3=1; % Lin control gains
omega = -k2*y-k3*theta; 
y_dot= bar_v * sin(theta);
theta_dot = omega;
xdot(1) = y_dot;
xdot(2) = theta_dot;

modulo = sqrt(y_dot^2 + theta_dot^2);
xdot(1) = 0.1*y_dot / modulo;
xdot(2) = 0.1*theta_dot / modulo;