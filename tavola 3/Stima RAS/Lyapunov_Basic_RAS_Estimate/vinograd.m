function dx = vinograd(in)

% ODE file for Vinograd system

x1=in(1);
x2=in(2);
r=x1^2+x2^2;
q=1+(x1^2+x2^2)^2;
dx(1,1) = x1^2*(x2-x1)+x2^5;
dx(2,1) = x2^2*(x2-2*x1);
dx=dx/(r*q);
