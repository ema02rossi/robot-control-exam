function J = get_Janalitico(rpy, J_g)
 
% This function computes the analytical jacobian
    
    phi = rpy(1);
    theta = rpy(2);
    psi = rpy(3);
    
    R = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);   % Rotation matrix to transform omega in rpy_dot
        0, cos(phi),            -sin(phi);
        0, sin(phi)/cos(theta), cos(phi)/cos(theta)];
    T_ga = blkdiag(eye(3),R);  % transformation matrix from geometic jacobian to analytical jacobian

    
    J = T_ga * J_g;  % analytical jacobian



end