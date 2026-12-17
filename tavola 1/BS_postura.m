%% Postura dinamica Back-stapping

q_des  = [5*pi/8; pi/4; pi/4; pi/3; -pi/6; pi/3];
dq_des = zeros(6,1);
ddq_des = zeros(6,1);

Ta_des = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q_des');
Ta_des = double(Ta_des);

xi_des = forward_kinematics(Ta_num);
dxi_des = zeros(6,1);


q_dyn0  = [-pi/2; pi/4; pi/6; pi/2; pi/6; pi];
dq_dyn0 = zeros(6,1);
ddq_dyn0 = zeros(6,1);

%%

Ta_num = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q_dyn0');
Ta_num = double(Ta_num);

xi_0 = forward_kinematics(Ta_num);
dxi_0 = zeros(6,1);

q = q_dyn0;
dq = dq_dyn0;
ddq = dq_dyn0;

xi = xi_0;

dt = 0.005;      
T  = 20;        
t  = 0:dt:T;

% ===== Carico dinamica =====
M_fun = load("M_fun.mat");
C_fun = load("C_fun.mat");
G_fun = load("G_fun.mat");

M_compute = M_fun.M_fun;
C_compute = C_fun.C_fun;
G_compute = G_fun.G_fun;
Jg_fun = matlabFunction(J_geom, 'Vars', {q1,q2,q3,q4,q5,q6});

%%
%  Guadagni 
K = diag([1 1 1 1 1 1]);     
Kd = diag([1 1 1 1 1 1]);   


Q   = zeros(6, numel(t));
E   = zeros(6, numel(t));
DQ  = zeros(6, numel(t));
DDQ = zeros(6, numel(t));
DQR = zeros(6, numel(t));
Q(:,1)  = q;
E(:,1) = wrapToPi(q_des - q);
DQ(:,1) = dq;

for k = 1:numel(t)

    disp(k);

    %calcoliamo q_des e dq_des al tempo k
    Jg = Jg_fun(q(1),q(2),q(3),q(4),q(5),q(6));

    Ta_num = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], q.');
    Ta_num = double(Ta_num);
    
    xi = forward_kinematics(Ta_num);
    rpy = xi(4:6);

    J_anal = get_Janalitico(rpy, Jg);

    dxi = J_anal * dq;
    drpy = dxi(4:6);

    dJ = get_J_dot(Jg,q,dq,rpy,drpy,J_geom_dot, q_symb, dq_symb);  

    % Inside the for loop
    e_xi = xi_des - xi;
    e_xi(4:6) = wrapToPi(e_xi(4:6)); % Fix 2: Wrap orientation

    de_xi = dxi_des - dxi; 

    % Fix 3: Use ddxi_des (which is 0 for setpoint)
    ddxi_des = zeros(6,1);
    dq_r = pinv(J_anal) * (dxi_des + K * e_xi);
    ddq_r = pinv(J_anal) * (ddxi_des + K*de_xi - dJ*dq_r);

    s = dq_r - dq;

    % if k == 1
    %     ddq_r = 0;
    % else
    %     ddq_r = (dq_r - DQR(:,k-1)) / dt; 
    % end


    %  dinamica numerica
    M = M_compute(q(1),q(2),q(3),q(4),q(5),q(6));
    C = C_compute(dq(1),dq(2),dq(3),dq(4),dq(5),dq(6), q(1),q(2),q(3),q(4),q(5),q(6));
    Gv = G_compute(q(1),q(2),q(3),q(4),q(5),q(6));

    % Tau CT
    tau = M*ddq_r + C*dq_r + Gv + Kd*s + J_anal'*e_xi;
    
    % --- accelerazione ---
    rhs = tau - C*dq - Gv;
    
    disp('il det di M è');
    disp(det(M));

    disp('le q sono');
    disp(q);

    ddq = M \ rhs;

    dq_new = dq + dt*ddq;
    q_new = wrapToPi(q + dt*dq_new);

    % aggiorno stato
    q  = q_new;
    dq = dq_new;

    % log
    Q(:,k)   = q;
    E(:,k) = wrapToPi(q_des - q);
    DQ(:,k)  = dq;
    DDQ(:,k) = ddq;
    DQR(:,k) = dq_r;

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
