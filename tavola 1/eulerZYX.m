function rpy = eulerZYX(Ta)

    R = Ta(1:3, 1:3);

    % pitch (theta)
    pitch = atan2(-R(3,1), sqrt(R(1,1)^2 + R(2,1)^2));

    %Check to avoid Gimbal lock singularities
    if abs(pitch) < pi/2 - 1e-6
        yaw = atan2(R(2,1), R(1,1));   % Yaw (psi)
        roll = atan2(R(3,2), R(3,3));  % Roll (phi)
    else
        yaw = atan2(-R(1,2), R(2,2));  
        roll = 0;                      
    end



    % yaw = atan2(R(2,1), R(1,1));   % Yaw (psi)
    % roll = atan2(R(3,2), R(3,3));  % Roll (phi)
 
    rpy = [roll; pitch; yaw];

end