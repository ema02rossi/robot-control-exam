function xdot = Non_GAS_23(t,in)

x1=in(1);
x2=in(2);
xdot(1,1) = 2*x2-6*x1/(1+x1^2)^2;
xdot(2,1) = -2*(x1+x2)/(1+x1^2)^2;

