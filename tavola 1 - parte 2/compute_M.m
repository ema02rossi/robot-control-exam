% TAVOLA 1 - calcola la matrice di massa M
function M = compute_M(q, m_uni, m_bar, I_z, l0, I_bar)

x = q(1);
y = q(2);
theta = q(3);
alpha = q(4);


M11 = m_uni + m_bar;
M12 = 0;
M13 = 0;
M14 = -m_bar*l0*cos(alpha)*cos(theta);
M21 = M12;
M22 = m_uni+m_bar;
M23 = 0;
M24 = -m_bar*l0*cos(alpha)*sin(theta);
M31 = M13;
M32 = M23;
M33 = I_z + I_bar*sin(alpha)^2;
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

end