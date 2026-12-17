function [R,P,Bp,ok]= RAS_region_bound(Ns,ff,Af,Np)
% Evaluates one inner approximation of the RAS at the origin
% for system x_dot=ff(x), approximated by X_dot=Af*x
% with Lyapunov function level set x'Px = R 
% Method: choose a random Q, hence P and V=x'Px;
% check Np random boundary points on the level sets
%
% Alternative method: uses SOS to check Vdot < 0 on the level set  
% Warning: SOS methods only work with polynomial systems in ff
% e.g. Rev_vanderpol OK, Non_gas not OK

% Generate Q_i symmetric, positive definite, random Q
Q=randn(Ns,Ns); 
Q=(Q*Q')/2; % Random symmetric positive definite matrix
P=lyap(Af',Q); % Solve Lyapunov equation
% Initialize level R, an upper and lower bound, and stop condition
Rh=Inf; 
% Rh=1e6; 
Rl=0; tol=1e-4; % tol choice can be critical  
R=tol; % was R=1. Starting from inside, to avoid problems with 
% non-simply connected {x| \dot V < 0} sets. (thanks to F. Cannoni)
% Bisection loop
while Rh-Rl>tol
    % Uncomment next line to use a sampling method to check a level curve
    %  [ok, ~]=EvalVdot_ff(Ns,P,R,ff,Np); 
    % Uncomment next line to use a SOS method to check a level curve     
    [ok]=EvalSOS_ff(Ns,P,R,ff);
    if ok==1 % If all random points verify Vdot <0, increase level 
        Rl=R;
        if (Rh==Inf)
            R=1.5*Rl;
        else
            R=Rl+(Rh-Rl)/2;
        end
    else % If not, decrease level 
        Rh=R;
        R=Rh-(Rh-Rl)/2;
%        [ok, ~]=EvalVdot_ff_tmp(Ns,P,R,ff,Np); % for debugging
    end
end
% Double check that the Rl level belongs to RAS (may not if too few Np)
    R=Rl;
    [ok, Bp]=EvalVdot_ff(Ns,P,Rl,ff,Np);
