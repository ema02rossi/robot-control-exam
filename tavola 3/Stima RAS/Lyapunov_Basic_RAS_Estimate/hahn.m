function xdot = hahn(in)

x1=in(1);
x2=in(2);
xdot(1) = -x1 + 2*(x1^2)*x2;
xdot(2) = -x2;