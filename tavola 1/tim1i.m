function T = tim1i(DH)

% ai alpha_i di theta_i

ai = DH(1);
ali = DH(2);
di = DH(3);
thi = DH(4);

T = [cos(thi) -sin(thi)*cos(ali)  sin(thi)*sin(ali) ai*cos(thi)
     sin(thi)  cos(thi)*cos(ali) -cos(thi)*sin(ali) ai*sin(thi)
     0         sin(ali)           cos(ali)          di
     0         0                  0                 1];