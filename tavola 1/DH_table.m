num_dof = 6;

%vector describing the systems as a serial kinematics chain
l = ['r', 'r', 'r', 'r', 'r', 'r']; 

% ai alpha_i di theta_i
DH = [0, -pi/2, l1, q1; %sh nella prima posizione
    l2, 0, 0, q2;
    0, pi/2, 0, q3;
    0, -pi/2, l3 + l4, q4;
    0, -pi/2, 0, q5 - pi/2;
    0, 0, l5 + l6, q6;];


Tr = cell(1,num_dof);
Ta = cell(1,num_dof);

for i=1:size(DH,1)

    Tr{i} = tim1i(DH(i,:));

    if i==1
        Ta{i} = Tr{i};
    else
        Ta{i} = Ta{i-1}*Tr{i};
    end
end

%compute the abosulte position of the mass center G of the sphere
P = Ta{num_dof}(1:3, 4);

%compute the symbolic jacobian of the system
J_geom = calcola_jacobiano_geometrico(Ta, l, P);

%debug
% simplify(Ta{3})
% simplify(subs(Ta{3},q3,0))
% simplify(subs(Ta{3},{q1,q2,q3},{0,0,0}))


