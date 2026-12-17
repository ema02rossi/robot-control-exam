%% postura

% kin gains
K = blkdiag(1,1,1,1,1,1); 

% computo postura desiderata

q_des = [pi; pi/2; pi/4; pi/3; -pi/6; pi];

Ta_des = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q_des');
Ta_des = double(Ta_des);

xi_des = forward_kinematics(Ta_des);


%computo postura iniziale i = 0

q_kin_i = [-pi/2; pi/4; pi/6; pi/2; pi/6; pi/8];

q_kin = q_kin_i;

dq_kin = zeros(6,1);   

Ta_i = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q_kin_i');
Ta_i = double(Ta_i);

xi_kin_i = forward_kinematics(Ta_i);

xi_kin = xi_kin_i;

%errori

e_xi_kin_i = xi_des - xi_kin_i;
e_xi_kin = e_xi_kin_i;

e_q_kin_i = wrapToPi(q_des - q_kin_i);
e_q_kin = e_q_kin_i;


% Control action (dq_kin)
u_kin = zeros(6,1);

% Sample time and simulation time
dt_kin = 0.01;  % [s]
t_max_kin = 10; % [s]
t_kin = 0:dt_kin:t_max_kin;



%% Control iteration loop
for i = t_kin(2:end)

    % Jacobian
    J_geom_i = subs(J_geom,[q1,q2,q3,q4,q5,q6],q_kin_i');
    J_geom_i = double(J_geom_i);
    
    orient_i = eulerZYX(Ta_i);

    J_ana_i = get_Janalitico(orient_i, J_geom_i);

    % CT control signal
    u_kin_i = pinv(J_ana_i)*(K*e_xi_kin_i);
    u_kin = [u_kin, u_kin_i];

    % Dynamics equation
    dq_kin_i = u_kin_i;

    % Joint variables
    q_kin_i = q_kin_i + dq_kin_i*dt_kin;
    dq_kin = [dq_kin, dq_kin_i];
    q_kin = [q_kin, q_kin_i];

    % Joint variables error
    e_q_kin_i = wrapToPi(q_des - q_kin_i);
    e_q_kin = [e_q_kin, e_q_kin_i];

    % Forward kinematics

    Ta_i = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q_kin_i');
    Ta_i = double(Ta_i);
    xi_kin_i = forward_kinematics(Ta_i);
    xi_kin = [xi_kin, xi_kin_i];

    % Posture error
    e_xi_kin_i = xi_des - xi_kin_i;
    e_xi_kin = [e_xi_kin, e_xi_kin_i];
   
end

%save('kin_post_control.mat', 'q_kin', 'dq_kin', 'e_q_kin', 'xi_kin', 'e_xi_kin', 'u_kin', 'dt_kin')

%% Kinematics control results plot

if 1

    % comparison between xi_kin and xi_des
    figure;
    subplot(3, 2, 1)
    plot(t_kin, xi_kin(1,:), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*xi_des(1,:), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('X_e_e [m]');
    legend('Real X_e_e', 'Desired X_e_e');
    
    subplot(3, 2, 3)
    plot(t_kin, xi_kin(2,:), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*xi_des(2,:), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Y_e_e [m]');
    legend('Real Y_e_e', 'Desired Y_e_e');
    
    subplot(3, 2, 5)
    plot(t_kin, xi_kin(3,:), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*xi_des(3,:), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Z_e_e [m]');
    legend('Real Z_e_e', 'Desired Z_e_e');
    
    subplot(3, 2, 2)
    plot(t_kin, rad2deg(xi_kin(4,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(xi_des(4,:)), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('phi [deg]');
    legend('Real phi', 'Desired phi');
    
    subplot(3, 2, 4)
    plot(t_kin, rad2deg(xi_kin(5,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(xi_des(5,:)), 'r');
    grid on; 
    xlabel('Time [sec]');  
    ylabel('theta [deg]');
    legend('Real theta', 'Desired theta');
    
    subplot(3, 2, 6)
    plot(t_kin, rad2deg(xi_kin(6,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(xi_des(6,:)), 'r');
    grid on;
    xlabel('Time [sec]'); 
    ylabel('psi [deg]');
    legend('Real psi', 'Desired psi');
    sgtitle('Operational space variables');

    % xi error
    figure;
    subplot(3, 2, 1)
    plot(t_kin, e_xi_kin(1,:));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('X_e_e error [m]');
    
    subplot(3, 2, 3)
    plot(t_kin, e_xi_kin(2,:));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Y_e_e error [m]');
    
    subplot(3, 2, 5)
    plot(t_kin, e_xi_kin(3,:));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Z_e_e error [m]');
    
    subplot(3, 2, 2)
    plot(t_kin, rad2deg(wrapToPi(e_xi_kin(4,:))));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('phi error [deg]');
    
    subplot(3, 2, 4)
    plot(t_kin, rad2deg(wrapToPi(e_xi_kin(5,:))));
    grid on; 
    xlabel('Time [sec]');  
    ylabel('theta error [deg]');
    
    subplot(3, 2, 6)
    plot(t_kin, rad2deg(wrapToPi(e_xi_kin(6,:))));
    grid on;
    xlabel('Time [sec]'); 
    ylabel('psi error [deg]');
    sgtitle('Operational space variables error');

    % comparison between q_kin and q_des
    figure;
    subplot(3, 2, 1)
    plot(t_kin, rad2deg(q_kin(1,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(1,:)), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('q1 [deg]');
    legend('Real q1', 'Desired q1');
    
    subplot(3, 2, 3)
    plot(t_kin, rad2deg(q_kin(2,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(2,:)), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('q2 [deg]');
    legend('Real q2', 'Desired q2');
    
    subplot(3, 2, 5)
    plot(t_kin, rad2deg(q_kin(3,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(3,:)), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('q3 [deg]');
    legend('Real q3', 'Desired q3');
    
    subplot(3, 2, 2)
    plot(t_kin, rad2deg(q_kin(4,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(4,:)), 'r');
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('q4 [deg]');
    legend('Real q4', 'Desired q4');
    
    subplot(3, 2, 4)
    plot(t_kin, rad2deg(q_kin(5,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(5,:)), 'r');
    grid on; 
    xlabel('Time [sec]');  
    ylabel('q5 [deg]');
    legend('Real q5', 'Desired q5');
    
    subplot(3, 2, 6)
    plot(t_kin, rad2deg(q_kin(6,:)), 'b');
    hold on;
    plot(t_kin, ones(size(t_kin))*rad2deg(q_des(6,:)), 'r');
    grid on;
    xlabel('Time [sec]'); 
    ylabel('q6 [deg]');
    legend('CT q6', 'Desired q6');
    sgtitle('Joint variables');

    % q error
    figure;
    subplot(3, 2, 1)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(1,:))));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Real error [deg]');
    
    subplot(3, 2, 3)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(2,:))));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Real error [deg]');
    
    subplot(3, 2, 5)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(3,:))));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Real error [deg]');
    
    subplot(3, 2, 2)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(4,:))));
    grid on; 
    xlabel('Time [sec]'); 
    ylabel('Real error [deg]');
    
    subplot(3, 2, 4)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(5,:))));
    grid on; 
    xlabel('Time [sec]');  
    ylabel('Real error [deg]');
    
    subplot(3, 2, 6)
    plot(t_kin, rad2deg(wrapToPi(e_q_kin(6,:))));
    grid on;
    xlabel('Time [sec]'); 
    ylabel('Real error [deg]');
    sgtitle('Joint variables error');

end