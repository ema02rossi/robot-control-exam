function xdot = Unicycle_Path_Lyap_Ctrl_23(t,in)

y=in(1); % This is y
theta=in(2); % This is theta
bar_v=1; % Forward velocity
kt=1; % Control gain
% omega = -y*sinc(theta)*bar_v-kt*theta; % Implicit definition of sinc is good for differentiation
if abs(theta) < eps  %Simulations work better with the explicit definition of sinc 
    mysinc=1;
else
    mysinc=sin(theta)/theta;
end
omega = -y*mysinc*bar_v-kt*theta;

y_dot= bar_v * sin(theta);
theta_dot = omega;
xdot(1,1) = y_dot;
xdot(2,1) = theta_dot;