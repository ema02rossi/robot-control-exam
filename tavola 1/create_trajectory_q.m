dt = 0.005;      
T  = 20;        
t  = 0:dt:T;

[xi_traj_des, dxi_traj_des, q_traj_des0] = Lissajous_generator(t,Ta);

Q_TRAJ_DES   = zeros(6, numel(t));
DQ_TRAJ_DES   = zeros(6, numel(t));
DDQ_TRAJ_DES   = zeros(6, numel(t));

q_des = q_traj_des0;

Jg_fun = matlabFunction(J_geom, 'Vars', {q1,q2,q3,q4,q5,q6});

for k = 1:numel(t)

    %calcoliamo q_des e dq_des al tempo k
    rpy_des = xi_des(4:6,k);
    Jg = Jg_fun(q_des(1),q_des(2),q_des(3),q_des(4),q_des(5),q_des(6));
    J_anal = get_Janalitico(rpy_des, Jg);

    dq_des =  J_anal \ dxi_des;

    if k == 1
        ddq_des = 0;
    else
        ddq_des = (dq_des - DQ_TRAJ_DES(:,k-1)) / dt;
    end
    
    Q_TRAJ_DES(:,k) = q_des;
    DQ_TRAJ_DES(:,k) = dq_des;
    DDQ_TRAJ_DES(:,k) = ddq_des;

    % aggiorno q_des al tempo k + 1
    q_des = q_des + dt * dq_des;


end

DDQ_TRAJ_DES(:,1) = DDQ_TRAJ_DES(:,1);