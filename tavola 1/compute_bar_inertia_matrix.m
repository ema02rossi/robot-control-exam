function I = compute_bar_inertia_matrix(l,m,e_eff)

    I1 = (m*l^2)/12;
    I2 = I1;
    if e_eff
        I3 =6 * I1;
    else
        I3 = 0;
    end
    
    I = diag([I1 I2 I3]);

end