function derivata = de_sinc(x)

if x == 0
    derivata = 0;

else
    derivata = -sin(x) / x^2 + cos(x) / x;


end