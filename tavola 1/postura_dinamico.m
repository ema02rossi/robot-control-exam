%% Postura dinamica PD + gravity compensation 

q_des  = [7*pi/8; pi/2; pi/4; pi/3; -pi/6; pi/6];
dq_des = zeros(6,1);

q_dyn0  = [-pi/7; pi/4; pi/6; pi/8; pi/6; pi/4];
dq_dyn0 = zeros(6,1);

q = q_dyn0;
dq = dq_dyn0;
ddq = 0; %inizializzazione provvisoria

%  Tempo 
dt = 0.01;      
T  = 20;         
t  = 0:dt:T;

%  Carico dinamica 
M_fun = load("M_fun.mat");
C_fun = load("C_fun.mat");
G_fun = load("G_fun.mat");

M_comput = M_fun.M_fun;
C_comput = C_fun.C_fun;
G_comput = G_fun.G_fun;


% Aumenta Kp per convergere più in fretta; aumenta Kd per smorzare oscillazioni.
Kp = 4*diag([1 1 1 1 1 0.1]);     
Kd = 2*diag([1 1 1 1 1 0.1]);  

% ===== Log =====
Q   = zeros(6, numel(t));
E   = zeros(6, numel(t));
DQ  = zeros(6, numel(t));
DDQ = zeros(6, numel(t));
Q(:,1)  = q;
E(:,1) = wrapToPi(q_des - q);
DQ(:,1) = dq;
for k = 2:numel(t)

    DDQ(:, k-1) = ddq;
    
    disp(k); 
    e  = wrapToPi(q_des - q);
    de = dq_des - dq;
    
    disp('inizio M');
    M = M_comput(q(1),q(2),q(3),q(4),q(5),q(6));
    disp('finisco M');
    
    disp('inizio C');
    C = C_comput(dq(1),dq(2),dq(3),dq(4),dq(5),dq(6), q(1),q(2),q(3),q(4),q(5),q(6));
    disp('finisco C');
    
    Gv = G_comput(q(1),q(2),q(3),q(4),q(5),q(6));

    %  controllo PD + gravità 
    tau = Kp*e + Kd*de + Gv;
    rhs = tau - C*dq - Gv;
    ddq = M \ rhs;
   

    % log
    Q(:,k)   = q;
    E(:,k) = wrapToPi(q_des - q);
    DQ(:,k)  = dq;
    DDQ(:,k) = ddq;

    % aggiorno stato
    dq = dq + dt*ddq;
    q = q + dt*dq;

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
