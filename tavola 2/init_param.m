% TAVOLA 2 - inizializzazione paramteri per simulazione

% accelerazione di gravità
g = 9.81;

% parametri dell'uniciclo

m_uni = 1.5;
I_z = 10;

% parametri barra metallica

m_bar = 1;
l0 = 0.5; % posizione del cdm della sbarra
I_bar = (1/12)*m_bar*l0^2;


%Inizializzazione delle variabili di stato

state0 = [-10; -17; -pi/16; pi/4];
dstate0 = [0; 0; 0; 0];

%calcolo la matrice di Coriolis in forma simbolica
syms x_s y_s theta_s alpha_s;
[C_sym, M_sym] = compute_symbolic_C(m_uni, I_z, m_bar, l0, I_bar);

%definisco i paramteri per il workspace
param = [g, m_uni, I_z, m_bar, l0, I_bar];

%modulo della v desiderata in controllo di traccia
v_des = 1;

%controllo di traiettoria

q0_t = [20,15, 0, 0.3];

v_t = 1;

omega_t = 0;

phi_t = 0;



