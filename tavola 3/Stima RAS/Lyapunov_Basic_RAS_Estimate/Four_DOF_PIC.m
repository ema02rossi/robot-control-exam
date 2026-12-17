function out = Four_DOF_PIC(in)
% versione con stato intero, inclusa posizione del carrello come uscita 
% Inputs redefined: 
% System States
x = in(1); % x
x_p  = in(2); % x_dot
theta   = in(3); % theta
theta_p = in(4); % theta_dot
% Controller States
xr = in(5:8); 
% System Parameters
M = 6/10; m = 0.4; b = 0.13;
L = 0.51; I = 0.0051; g = 0.98;
%Controller Parameters
Ar = [-9.5000 2.5000; 2.0000 0];
Br = [16; 0];
Cr =[-6.5625    9.3750];
Dr = [30];
% Controlled Pendulum Dynamics 
% y=theta; % Output of the controlled system
% u=-(Cr*xr+Dr*theta); % Output of the controller, input to the nonlinear system
Delta = (I + m*L^2)*(M + m) - m^2*L^2;
x_pp = ((I + m*L^2) * (-(Cr*xr+Dr*theta) - b*x_p -m*L*sin(theta)*theta_p^2) + m^2*L^2*g*cos(theta)*sin(theta))/Delta;
theta_pp = (m*L*cos(theta)*(-(Cr*xr+Dr*theta) - b*x_p -m*L*sin(theta)*theta_p^2) - + (M+m)*m*L*g*sin(theta))/Delta;
xr_p = Ar*xr+Br*theta;
% Out
out (1,1) = x_p;
out (2,1) = x_pp;
out (3,1) = theta_p;
out (4,1) = theta_pp;
out (5:6,1) = xr_p;