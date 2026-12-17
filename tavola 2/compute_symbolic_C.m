function [C,M] = compute_symbolic_C(m_uni, I_z, m_bar, l0, I_bar)
%scriviamo la M in forma simbolica

syms x_s y_s theta_s alpha_s dx_s dy_s dtheta_s dalpha_s;

q = [x_s, y_s, theta_s, alpha_s];

dq = [dx_s, dy_s, dtheta_s, dalpha_s];

num_dof = 4; %dimensione del vettore di stato

M11 = m_uni + m_bar;
M12 = 0;
M13 = 0;
M14 = -m_bar*l0*cos(alpha_s)*cos(theta_s);
M21 = M12;
M22 = m_uni+m_bar;
M23 = 0;
M24 = -m_bar*l0*cos(alpha_s)*sin(theta_s);
M31 = M13;
M32 = M23;
M33 = I_z + I_bar*sin(alpha_s)^2;
M34 = 0;
M41 = M14;
M42 = M24;
M43 = M34;
M44 = m_bar*l0^2+I_bar;

%compilo M
M = (1/2)*[M11, M12, M13, M14;
    M21, M22, M23, M24;
    M31, M32, M33, M34;
    M41, M42, M43, M44];


C = sym(zeros(num_dof, num_dof)); % initialize C matrix

Gamma = sym(zeros(num_dof, num_dof, num_dof)); %tensor containing Christoffel symMols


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



end