%% calcola la matrice C di Coriolis

C = sym(zeros(6, 6)); % initialize C matrix

Gamma = sym(zeros(6, 6, 6)); %tensor containing Christoffel symbols

num_dof = 6;


% for cycle to compile Gamma tensor
for i = 1:num_dof

    for j = 1:num_dof

        for k = 1:num_dof
            Gamma(i,j,k) = sym(1/2) * (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) - diff(M(j,k), q(i)));
        end
    end
end

%compute cij elements of C

for i = 1:num_dof

    for j = 1:num_dof

        c_ij = sym(0);

        for k = 1:num_dof
            c_ij = c_ij + Gamma(i,j,k)*dq(k);
        end

        C(i, j) = c_ij;
    end
end

