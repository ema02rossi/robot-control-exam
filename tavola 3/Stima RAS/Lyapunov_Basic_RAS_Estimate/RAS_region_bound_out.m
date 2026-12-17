function [R,P,Bp,ok]= RAS_region_bound_out(Ns,ff,Af,Np,Abox_out, bbox_out)
% Evaluates one inner approximation of the RAS at the origin
% for system x_dot=ff(x), approximated by X_dot=Af*x
% with Lyapunov function level set x'P'x = R 
% checking Np random boundary points on the level set
% such that the level sets are within limits Abox_out x - bbox_out <= 0

% Generate Q_i symmetric, positive definite, random Q
Q=randn(Ns,Ns); Q=(Q*Q')/2; % Random symmetric positive definite matrix
P=lyap(Af',Q); % Solve Lyapunov equation
% Initialize level R, an upper and lower bound, and stop condition
% was R=1; Rh=Inf; Rl=0; tol=1e-4; % 
Rh=Inf; Rl=0; tol=1e-4; % tol choice can be critical  
R=tol; % was R=1. Starting from inside, to avoid problems with 
% non-simply connected {x| \dot V < 0} sets. (thanks to F. Cannoni)
% Bisection loop
while Rh-Rl>tol
     [ok, ~]=EvalVdot_ff_out(Ns,P,R,ff,Np,Abox_out,bbox_out); 
    if ok==1 % If all random points verify Vdot <0, increase level 
        Rl=R;
        if (Rh==Inf)
            R=1.5*R;
        else
            R=R+(Rh-R)/2;
        end
    else % If not, decrease level 
        Rh=R;
        R=R-(R-Rl)/2;
    end
end
% Double check that the Rl level belongs to RAS (may not if too few Np)
    R=Rl;
    [ok, Bp]=EvalVdot_ff_out(Ns,P,Rl,ff,Np,Abox_out,bbox_out);
