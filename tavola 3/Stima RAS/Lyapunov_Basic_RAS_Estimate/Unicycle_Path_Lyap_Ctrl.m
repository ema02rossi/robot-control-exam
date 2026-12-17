function xdot = Unicycle_Path_Lyap_Ctrl(in)

y=in(1); % This is y
theta=in(2); % This is theta
bar_v=1; % Forward velocity
kt=1; % Control gain

% Implicit definition of sinc is good for differentiation
omega = -y*sinc(theta/pi)*bar_v-kt*theta; 

% Simulations work better with the explicit definition of sinc 
% if abs(theta) < eps  
%     mysinc=1;
% else
%     mysinc=sin(theta)/theta;
% end
% omega = -y*mysinc*bar_v-kt*theta;

y_dot= bar_v * sin(theta);
theta_dot = omega;
xdot(1,1) = y_dot;
xdot(2,1) = theta_dot;