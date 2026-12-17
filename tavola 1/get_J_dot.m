function dJ = get_J_dot(J_g,q,dq,rpy,rpy_dot, J_geom_dot, q_symb, dq_symb)
 
%This function computes the derivateve of the analytical jacobian

    q1 = q_symb(1);
    q2 = q_symb(2);
    q3 = q_symb(3);
    q4 = q_symb(4);
    q5 = q_symb(5);
    q6 = q_symb(6);

    dq1 = dq_symb(1);
    dq2 = dq_symb(2);
    dq3 = dq_symb(3);
    dq4 = dq_symb(4);
    dq5 = dq_symb(5);
    dq6 = dq_symb(6);

    phi = rpy(1);
    theta = rpy(2);
    phi_dot = rpy_dot(1);
    theta_dot = rpy_dot(2);
    
    R = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);   % Rotation matrix to transform rpy_dot in omega
        0, cos(phi),            -sin(phi);
        0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

    R_dot = [0, cos(phi)*phi_dot*tan(theta) + sin(phi)*sec(theta)^2*theta_dot, -sin(phi)*phi_dot*tan(theta) + cos(phi)*sec(theta)^2*theta_dot;                      % Derivative of the rotation matrix to transform rpy_dot in omega
         0, -sin(phi)*phi_dot, -cos(phi)*phi_dot;
         0, cos(phi)*phi_dot/cos(theta) + sin(phi)*sin(theta)*theta_dot/cos(theta)^2, -sin(phi)*phi_dot/cos(theta) + cos(phi)*sin(theta)*theta_dot/cos(theta)^2];

    T_ga = blkdiag(eye(3),R);  % transformation matrix from geometic jacobian to analytical jacobian
    
    dT_ga = blkdiag(zeros(3),R_dot);  % drivative of the transformation matrix from geometic jacobian to analytical jacobian
   
    
    dJ_g = subs(J_geom_dot, ...
    [q1 q2 q3 q4 q5 q6, dq1 dq2 dq3 dq4 dq5 dq6], ...
    [q.', dq.']);  % derivative of geometric jacobian

    dJ_g = double(dJ_g);


    dJ = dT_ga * J_g + T_ga * dJ_g;
    dJ = double(dJ);

end