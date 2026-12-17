function xdot = r_vanderpol(in)

x1=in(1);
x2=in(2);
xdot(1,1) = - x2;
xdot(2,1) =  x1 - (1-x1^2)*x2;

% function dx = r_vanderpol_23(t,x)
% % ODE file for Van der Pol oscillator
% dx(1,1) = -x(2);
% dx(2,1) = x(1) - (1-x(1)^2)*x(2);