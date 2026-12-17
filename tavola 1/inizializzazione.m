%% inizializzazione parametri

%definisco le veariabili di giunto
syms q1 q2 q3 q4 q5 q6
syms dq1 dq2 dq3 dq4 dq5 dq6
syms a1_sym a2_sym a3_sym a4_sym%parametri incogniti per l'adattivo cinematico


q_symb = [q1, q2, q3, q4, q5, q6];

dq_symb = [dq1 dq2 dq3 dq4 dq5 dq6];

% lunghezza link
l1 = 0.320;
l2 = 0.400;    %a2_sym;  %0.400;
l3 = 0.100;   %a3_sym;   %0.100;
l4 = 0.300;   %a4_sym;       %0.300;
l5 = 0.065;
l6 = 0.200;
%sh = 0.100;

param_veri = [l2;l3;l4];
init_param = [(l2 + 0.1); (l3 + 0.2); (l4 + 0.3)];

% linear density
ro_link = 7; % kg/m

% definisco masse

m1 = ro_link * l1; % massa del primo link
m2 = ro_link * l2; % massa del secondo link
m3 = ro_link * l3; % massa del terzo link
m4 = ro_link * l4; % massa del quarto link
m5 = ro_link * l5; % massa del quinto link
m6 = ro_link * l6; % massa del sesto link

Mass = [m1 m2 m3 m4 m5 m6];


lunghezze_link = [l1 l2 l3 l4 l5 l6];%sh

%% controllo di postura

%q0 = zeros(6,1);
q0 = [pi/5; pi/3; -pi/5; -pi/3; pi/5; pi/6];
Ta_num = subs(Ta{6}, [q1 q2 q3 q4 q5 q6], q0');
Ta_num = double(Ta_num);
xi0 = forward_kinematics(Ta_num);
%dq0
dq0 = [1 0 0 0.2 0.3 1];

% qdes
qdes = [pi/2; -pi/4; pi/2; -pi/3; pi/3; pi/3];
Ta_num = subs(Ta{6}, [q1 q2 q3 q4 q5 q6], qdes');
%Ta_num = double(Ta_num);
xi_des = forward_kinematics(Ta_num);

%dqdes
dqdes = [0 0 0 0 0 0];

%% controllo di traiettoria

w = 1; % [rad/s] velocità angolare con cui viene percorsa la traiettoria


l1 = lunghezze_link(1);
l2 = lunghezze_link(2);
l3 = lunghezze_link(3);
l4 = lunghezze_link(4);
l5 = lunghezze_link(5);
l6 = lunghezze_link(6);

 %% controllo di traccia
r = l2;
z_traccia = (l1 + l3 + l4)/2;
alpha_traccia = 1/r;

param_traccia = [r,z_traccia,alpha_traccia];

%% controllo di postura ridondante
W = eye(6);


%% controllo pd con compensazione di gravità
Kp = eye(6);

Kd = eye(6);

%calcolo il regressore
% xi = forward_kinematics(Ta{6});
% rpy = xi(4:6);
% J_anal = get_Janalitico(rpy, J_geom);
% disp(size(J_anal));
% Y_sym = jacobian(J_anal*(dq_symb.'),[a2_sym; a3_sym; a4_sym]);
% Y_sym = simplify(Y_sym);