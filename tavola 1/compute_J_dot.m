function dJ = get_J_dot(dq,Ta,rpy,rpy_dot)
 
%This function computes the derivateve of the analytical jacobian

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

    J_g  = zeros(6,6);  % geometric jacobian
    
    z = cell(7,1);
    w = cell(7,1);
    z_dot = cell(7,1);
    O = cell(7,1);
    O_dot = cell(7,1);

    z{1} = [0 0 1]';
    O{1} = [0 0 0]';
    w{1} = [0 0 0]';
    z_dot{1} = [0 0 0]';
    O_dot{1} = [0 0 0]';
    
    dJ_g = zeros(6,6);  % derivative of geometric jacobian

    for i=1:6
            
        z{i+1} = Ta{i}(1:3,3);
        O{i+1} = Ta{i}(1:3,4);
        w{i+1} = w{i} + z{i}*dq(i);
        z_dot{i+1} = cross(w{i+1},z{i+1});
        O_dot{i+1} = [0 0 0]';
        for k=1:i
            O_dot{i+1} = O_dot{i+1} + cross((z{k}*dq(k)),(O_dot{i+1}-O_dot{k})); 
        end

    end    
    
    w6_mat = [0,      -w{7}(3), w{7}(2);
              w{7}(3), 0,      -w{7}(1);
             -w{7}(2), w{7}(1),     0  ];
    R6_dot = Ta{6}(1:3,1:3) * w6_mat;
    Ta6_dot = [R6_dot, O_dot{7};
               0, 0, 0,      1];
    
    for i=1:6
        
        J_g(:,i) = [cross(z{i},(Ta{6}(1:3,:)*[0 0 0.050*sqrt(2) 1]' - O{i}));
                                                                        z{i}];
        dJ_g(:,i) = [cross(z_dot{i},(Ta{6}(1:3,:)*[0 0 0.050*sqrt(2) 1]'-O{i}))+cross(z{i},(Ta6_dot(1:3,:)*[0 0 0.050*sqrt(2) 1]'-O_dot{i}));
                                                                                                                                    z_dot{i}];        
    
    end

    dJ = dT_ga * J_g + T_ga * dJ_g;

end