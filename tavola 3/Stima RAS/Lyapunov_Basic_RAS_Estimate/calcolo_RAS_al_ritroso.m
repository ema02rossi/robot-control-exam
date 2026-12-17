theta = out.theta;

y = out.y;

vec = zeros(1, 52);

for i = 1 : 52

    vec(2*i) = y.data(i);
    vec(2*i-1) = theta.data(i);

end    


plot(vec);

