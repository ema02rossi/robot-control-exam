function [xi_desy, dxi_desy, qd_init] = Lissajous_generator(t,Ta)

% Inversione della cinematica per generazione traiettoria desiderata

%definisco la posizione di partenza (end effector in (l2+l5+l6,0,l1+l3+l4))
qd_init = zeros(6,1);
Ta_num = subs(Ta{6}, [q1, q2, q3, q4, q5, q6], qd_init');
Ta_num = double(Ta_num);
xid_init = forward_kinematics(Ta_num);

%definisco la Lissajous che parte da xid_init

% Definisco i parametri per la traiettoria Lissajous
Ax = xid_init; 
Ay = Ax/2; 
Az = 0;

omega_x = pi/2; 
omega_y = omega_x/2; 
omega_z = 0;



% Genero la traiettoria Lissajous nel tempo
x_desi = Ax * cos(omega_x * t);
y_desi = Ay * sin(omega_y * t) + xid_init(2);
z_desi = Az * cos(omega_z * t) + xid_init(3);
rpy_desi = xid_init(4:6) * ones(size(t)); 

xi_desy = [x_desi;y_desi;z_desi;rpy_desi];

% Genero la derivata come segnale temporale
dx_desi = -omega_x * Ax * sin(omega_x * t);
dy_desi = omega_y * Ay * cos(omega_y * t);
dz_desi = -omega_z * Az * sin(omega_z * t);
drpy_desi = zeros(3,1); 

dxi_desy = [dx_desi;dy_desi;dz_desi;drpy_desi];


% % Genero la derivata seconda come segnale temporale
% ddx_desi = -omega_x^2 * Ax * cos(omega_x * t);
% ddy_desi = -omega_y^2 * Ay * sin(omega_y * t);
% ddz_desi = -omega_z^2 * Az * cos(omega_z * t);
% ddrpy_desi = zeros(3,1); 
% 
% ddxi_desy = [ddx_desi;ddy_desi;ddz_desi;ddrpy_desi];





end