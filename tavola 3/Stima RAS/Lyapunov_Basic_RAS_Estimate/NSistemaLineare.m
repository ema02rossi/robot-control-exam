function xp = NSistemaLineare(in)

% Ingressi;
% a) Stato
x = in(1:3);
% b) Ingressi
u = in(4);

Ar=[-0.2101    1.4804    0.3849;
    2.0000         0         0;
         0    0.5000         0];
    Br= [1; 0; 0]; 
xp=Ar*x+Br*u;
