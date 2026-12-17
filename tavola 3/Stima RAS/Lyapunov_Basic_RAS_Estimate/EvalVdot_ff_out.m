function [ok, Bp]=EvalVdot_ff_out(Ns,P,R,ff,Np,Abox_out,bbox_out) 
% Evaluates V_dot at Np points on the boundary 
% of a level set V= x'Px = R
% Returns ok=1 if all points verify V_dot < 0
% and Abox_out x -bbox_out <= 0
% Returns also matrix Bp of boundary points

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
    % Updates 
    Bp(:,i)=x;
    i=i+1;ok=(vdot<0 & isinBox(x,Abox_out,bbox_out));
end
