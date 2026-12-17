function dx = r_vanderpol_23(t,x)
% ODE file for Van der Pol oscillator
dx(1,1) = -x(2);
dx(2,1) = x(1) - (1-x(1)^2)*x(2);