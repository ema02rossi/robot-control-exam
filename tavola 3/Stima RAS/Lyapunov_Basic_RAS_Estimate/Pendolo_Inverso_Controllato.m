function out = Pendolo_Inverso_Controllato(in)
% Stato ridotto a tre, eliminando la posizione del carrello
% per evitare che il sistema controllato abbia polo nell'origine
% che rende impossibile risolvere l'equazione di Lyapunov con P p.d.
% NON è la realizzazione minima di Matlab della G(s) usata in 
% Esercitazione 1 

% System States
x_p  = in(1); % x_dot
theta   = in(2); % theta
theta_p = in(3); % theta_dot
%Controller States
xr  = in(4:6); 
% System Parameters
M = 6/10;m = 0.4;b = 0.13;
L = 0.51;I = 0.0051;g = 0.98;
%LQR Controller Parameters
Ar = [-8.1788, -7.2056, 0.8525;
    4.0000, 0, 0;
    0, 1.0000, 0];
Br =[8; 0; 0];
Cr =[-2.7362, -1.2800, -0.1287];
Dr = [0];
% Ar = [-9.5000 2.5000; 2.0000 0];
% Br = [16; 0];
% Cr =[-6.5625    9.3750];
% Dr = [30];
% Controlled Pendulum Dynamics 
uc = theta; % Input to the controller = system's output 
us = Cr*xr+Dr*uc; % Input to the systems = controller's output
Delta = (I + m*L^2)*(M + m) - m^2*L^2;
x_pp = ((I + m*L^2) * (us - b*x_p -m*L*sin(theta)*theta_p^2) + m^2*L^2*g*cos(theta)*sin(theta))/Delta;
theta_pp = (m*L*cos(theta)*(us - b*x_p -m*L*sin(theta)*theta_p^2) + (M+m)*m*L*g*sin(theta))/Delta;
xr_p = Ar*xr+Br*uc; 
% Out
out (1,1) = x_pp;
out (2,1) = theta_p;
out (3,1) = theta_pp;
out (4:6,1) = xr_p;