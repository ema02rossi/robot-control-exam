function xdot = three_d_example_23(t,in)

x1=in(1);
x2=in(2);
x3=in(3);
xdot(1,1) = -x1^1+x2^2+x3^2;
xdot(2,1) = +x1^2-x2^1+x3^2;
xdot(3,1) = +x1^2+x2^2-x3^1;
