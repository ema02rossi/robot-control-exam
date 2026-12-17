function [ok, Bp]=EvalVdot_ff_tmp(Ns,P,R,ff,Np) 
% Evaluates V_dot at Np points on the boundary 
% of a level set V= x'Px = R
% Returns ok=1 if all points verify V_dot < 0
% and matrix Bp of boundary points

% Level sets are x'Px=x'M^{-T}*M^{-1}x = y'y=R;
M=inv(sqrtm(P)); % x=My;
% Initialize variables
ok=1; i=1; Bp=zeros(Ns,Np);
while ok && (i<=Np)
    % y: random vector on level set
    y=randn(Ns,1);   % Random vector  
    y=sqrt(R)*y/norm(y); % Normalize length
    x=M*y; % Original coordinates
    % Evaluate Vdot in z
    vdot=2*x'*P*ff(x);
    if vdot>0
        x
        vdot
    end
    % Updates 
    Bp(:,i)=x;
    i=i+1;
    ok=(vdot<0);
end
