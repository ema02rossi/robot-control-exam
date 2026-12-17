function out = SistemaNONLineare(in)

% Ingressi;
% a) Stato
x1 = in(1);
x2 = in(2);
x3 = in(3);
x4 = in(4);
% b) Ingressi
F = in(5);

% Parametri del sistema
M = 6/10;
m = 0.4;
b = 0.13;
L = 0.51;
I = 0.0051;
g = 0.98;

% Dinamica non lineare
x1_p = x2;
x2_p = (m^2*g*L^2*(M+m)*cos(x3)*sin(x3)-b*(I+m*L^2)*x2-m*L*sin(x3)*(I+m*L^2)*x4^2+(I+m*L^2)*F)/(I*(M+m)+M*m*L^2+m^2*L^2*sin(x3)^2);
x3_p = x4;
x4_p = m*(g*L*sin(x3)*(M+m)-L*cos(x3)*b*x2-m*L^2*cos(x3)*sin(x3)*x4^2+L*cos(x3)*F)/(I*(M+m)+M*m*L^2+m^2*L^2*sin(x3)^2);

% Uscite
out (1) = x1_p;
out (2) = x2_p;
out (3) = x3_p;
out (4) = x4_p;