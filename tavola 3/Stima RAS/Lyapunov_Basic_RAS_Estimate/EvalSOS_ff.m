function [ok]=EvalSOS_ff(Ns,P,R,ff)
% Evaluates V_dot<0 using SOS programming
% of a level set V= x'Px = R
% Returns ok=1 if all points verify V_dot < 0

addpath('sedumi'); % Importa Sedumi, solver usato per l'ottimizzazione: https://github.com/SQLP/SeDuMi
addpath('SOSTOOLS') % SOSTools, per scrivere e risolvere il problema SOS: https://www.cds.caltech.edu/sostools/

P = sym(P);
R = sym(R);
x=sym("x",[Ns,1]);
ffsym=ff(x); % This is a symbolic version of the dynamics
proginit = sosprogram(x);

[proginit,Sigma] = sospolyvar(proginit,x.^2,'wscoeff'); 
Sigma
% Uncomment this line to create a SOS polynomial Sigma with two free coefficients c1, c2
% Sigma = c1*x1^2 + c2*x2^2
% [proginit,Sigma] = sospolyvar(proginit,monomials(x,[1,2])); 
% Uncomment this line to create a SOS polynomial Sigma with free coefficients ci
% Sigma = c1*x1 + c2*x2 + c3*x1*x2+ c4 x1^2+ c5*x2^2

V = x.'*P*x; % Quadratic Lyapunov function
ell = x.'*x*1e-6;

% If for some SOS Sigma, Vdot <= Sigma (V-R), then within the R level curve 
% Vdot is non positive
% If Vdot + ell <= Sigma (V-R), then within the R level curve Vdot is negative
ineq = -(2*x.'*P*ffsym+ell)+Sigma*(V-R);

proginit = sosineq(proginit,ineq); % Initializes the SOS solving problem
options.simplify = 'on';

[proginit,INFO] = sossolve(proginit,options); % Searches for a SOS Sigma
ok = INFO.pinf==0 && INFO.dinf==0 && INFO.numerr==0;

return