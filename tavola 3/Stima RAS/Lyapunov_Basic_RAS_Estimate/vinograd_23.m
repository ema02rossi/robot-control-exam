function dx = vinograd_23(t,x)

% ODE file for Vinograd system

x1=x(1);
x2=x(2);
r=x1^2+x2^2;
q=1+(x1^2+x2^2)^2;
dx(1,1) = x1^2*(x2-x1)+x2^5;
dx(2,1) = x2^2*(x2-2*x1);
dx=dx/(r*q);
