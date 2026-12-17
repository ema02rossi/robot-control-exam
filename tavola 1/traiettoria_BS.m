%% Traiettoria dinamica BS

q_dyn0  = [-pi/2; pi/4; pi/6; pi/2; pi/6; pi/2];
dq_dyn0 = zeros(6,1);
ddq_dyn0 = zeros(6,1);

q = q_dyn0;
dq = dq_dyn0;
ddq = dq_dyn0;

dt = 0.005;      
T  = 20;        
t  = 0:dt:T;


% Carico dinamica 
M_dyn = load("M_matrix.mat");
C_dyn = load("C_matrix.mat");
G_dyn = load("G_matrix.mat");

M_fun = matlabFunction(M_dyn.M, 'Vars', {q1,q2,q3,q4,q5,q6});
C_fun = matlabFunction(C_dyn.C, 'Vars', {dq1,dq2,dq3,dq4,dq5,dq6,q1,q2,q3,q4,q5,q6});
G_fun = matlabFunction(G_dyn.G, 'Vars', {q1,q2,q3,q4,q5,q6});

%  Guadagni 
Kp = 2*diag([1 1 1 1 1 1]);     
Kd = diag([1 1 1 1 1 1]);   


Q   = zeros(6, numel(t));
E   = zeros(6, numel(t));
DQ  = zeros(6, numel(t));
DDQ = zeros(6, numel(t));
Q(:,1)  = q;
E(:,1) = wrapToPi(q_des - q);
DQ(:,1) = dq;


for k = 1:numel(t)

    q_des = Q_TRAJ_DES(:,k);
    dq_des = DQ_TRAJ_DES(:,k);
    ddq_des = DDQ_TRAJ_DES(:,k);

    xi_des = xi_traj_des(k);
    dxi_des = dxi_traj_des(k);
    Ta_num = double(subs(Ta{6}, q));
    xi = forward_kinematics(Ta_num);

    rpy = xi(4:6); 
    Jg = Jg_fun(q(1),q(2),q(3),q(4),q(5),q(6));
    J_anal = get_Janalitico(rpy, Jg);

    %calcolo e_xi, dq_r ed s
    e_xi = xi_des - xi;
    dq_r = pinv(J_anal) * (dxi_des + Kp * e_xi);
    s = dq_r - dq;

    if k == 1
        ddq_r = 0;
    else
        ddq_r = (dq_r - DQ_R(:, k-1)) / dt;
    end


    %  dinamica numerica
    M = M_fun(q(1),q(2),q(3),q(4),q(5),q(6));
    C = C_fun(dq(1),dq(2),dq(3),dq(4),dq(5),dq(6), q(1),q(2),q(3),q(4),q(5),q(6));
    Gv = G_fun(q(1),q(2),q(3),q(4),q(5),q(6));

    % Tau CT
    tau = M * ddq_r + C * dq_r + G + Kd * s + (J_anal') * e_xi;
    
    %  accelerazione
    rhs = tau - C*dq - Gv;

    ddq = M \ rhs;

    dq_new = dq + dt*ddq;
    q_new = wrapToPi(q + dt*dq_new);

    % aggiorno stato
    q  = q_new;
    dq = dq_new;

    % log
    DQ_R(:, k) = dq_r;
    Q(:,k)   = q;
    E(:,k) = wrapToPi(q_des - q);
    DQ(:,k)  = dq;
    DDQ(:,k) = ddq;
end

%% ===== Plot =====
figure;
for i = 1:6
    subplot(3,2,i);
    plot(t, Q(i,:));
    grid on;
    xlabel('t [s]');
    ylabel(sprintf('q_%d [rad]', i));
    title(sprintf('q_%d(t)', i));
end

figure;
for i = 1:6
    subplot(3,2,i);
    plot(t, DQ(i,:));
    grid on;
    xlabel('t [s]');
    ylabel(sprintf('\\dot{q}_%d [rad/s]', i));
    title(sprintf('\\dot{q}_%d(t)', i));
end


figure;
for i = 1:6
    subplot(3,2,i);
    plot(t, E(i,:));
    grid on;
    xlabel('t [s]');
    ylabel(sprintf('Errore %d', i));
    title(sprintf('Error %d', i));
end