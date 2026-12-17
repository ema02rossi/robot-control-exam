clear; clc;

S = load('C_matrix.mat');

%recupera la variabile
C  = S.C;

% 3) definisco le variabili simboliche di input
syms q1 q2 q3 q4 q5 q6 dq1 dq2 dq3 dq4 dq5 dq6

%
q  = sym('q',  [6 1], 'real');
dq = sym('dq', [6 1], 'real');

%
C_vec = subs(C, ...
    [q1 q2 q3 q4 q5 q6 dq1 dq2 dq3 dq4 dq5 dq6], ...
    [q.' dq.']);  

% genera file funzione numerica
matlabFunction(C_vec, ...
    'File', 'C_fun', ...
    'Vars', {q, dq}, ...
    'Optimize', true);

