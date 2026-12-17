%% trovo il sistema nella forma DX = F(X) + H(x) * u
% q = (x, y, theta, alpha)
% X = (q, dq)
% Mddq + Cdq + G = V * u;

syms x_s y_s theta_s alpha_s dx_s dy_s dtheta_s dalpha_s v_s w_s

u_sym = [v_s; w_s];

q = [x_s; y_s; theta_s; alpha_s];

dq = [dx_s; dy_s; dtheta_s; dalpha_s];

[C_sym, M_sym] = compute_symbolic_C(m_uni, I_z, m_bar, l0, I_bar);

G = -[0; 0; 0; m_bar*g*l0*sin(alpha_s)];

V = [cos(theta_s), 0; sin(theta_s), 0; 0, 1; 0, 0];

C_sym = simplify(C_sym);
M_sym = simplify(M_sym);

bb = simplify(C_sym * dq + G);

ddq = simplify(M_sym \ bb);

F = [dq; ddq];

H = [zeros(4,2) ; simplify(M_sym \ V)];

%% calcolo A,B del linearizzato
X_sym = [q;dq];
Xdot_sym = simplify( F + H*u_sym ); 

A_sym = jacobian(Xdot_sym, X_sym);
B_sym = jacobian(Xdot_sym, u_sym); 

A = matlabFunction(A_sym, 'Vars', {X_sym, u_sym});
B = matlabFunction(B_sym, 'Vars', {X_sym, u_sym});
%% Linearizzo in X = zeros e u=0

X0 = [0;0;0;0;0;0;0;0];
u0 = [1;0];

A0 = A(X0,u0);
B0 = B(X0,u0);

%%
R = ctrb(A0,B0);
disp("Rango della matrice di raggiungibilità: " + rank(R));

%% forma di Kalman
n = size(A0,1);
m = size(B0,2);

C = eye(n);              % va bene così: serve solo per chiamare ctrbf
[Ac,Bc,Cc,T,k] = ctrbf(A0,B0,C);

% k = dimensione della parte controllabile (dovrebbe essere 6)
A_un = Ac(sum(k)+1:8, sum(k)+1:8);      % blocco non controllabile

%% Osservabilità lineare
Id = eye(8,8);
C0 = Id(3:6,:);
O = obsv(A0,C0);

disp("Rango della matrice di osservabilità: " + rank(O));

Tun = null(O);                 % 8 x (n-rank(O))
size(Tun)

stateNames = ["x","y","theta","alpha","dx","dy","dtheta","dalpha"]; % adattalo al tuo ordine

for i = 1:size(Tun,2)
    v = Tun(:,i);
    v = v./max(abs(v));  % normalizzo
    disp("Direzione non osservabile #" + i)
    disp(table(stateNames', v, 'VariableNames', {'state','weight'}))
end

%% SISTEMA NON LINEARE - Raggiungibilità
   
L = simplify(lieBracket(F, H, X_sym));
L2 = simplify(lieBracket(H, L, X_sym));
L3 = lieBracket(f, L, X_sym);
L4 = lieBracket(G, L3, X_sym);
% L2 = lieBracket(f, L, X_sym);
% L3 = lieBracket(f, L2, X_sym);
% L4 = lieBracket(f, L3, X_sym);
% L5 = lieBracket(f, L4, X_sym);

G_sym = matlabFunction(G,'vars',[alfa,beta]);
L_sym = matlabFunction(L,'vars',[alfa,alfa_dot,beta,beta_dot]);
L2_sym = matlabFunction(L2,'vars',[alfa,alfa_dot,beta,beta_dot]);
L3_sym = matlabFunction(L3,'vars',[alfa,alfa_dot,beta,beta_dot]);
L4_sym = matlabFunction(L4,'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_1_sym = matlabFunction(L5(1),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_2_sym = matlabFunction(L5(2),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_3_sym = matlabFunction(L5(3),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_4_sym = matlabFunction(L5(4),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_5_sym = matlabFunction(L5(5),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_6_sym = matlabFunction(L5(6),'vars',[alfa,alfa_dot,beta,beta_dot]);
L5_sym = [L5_1_sym; L5_2_sym; L5_3_sym; L5_4_sym; L5_5_sym; L5_6_sym];

Delta = [G, L, L2, L3, L4, L5];
Delta_sym = [G_sym, L_sym, L2_sym, L3_sym, L4_sym, L5_sym];
disp("Rango di Delta: " + rank(Delta));
Delta0 = subs(Delta,[alfa,alfa_dot,beta,beta_dot], [0,0,0,0]);
disp("Rango di Delta0: " + rank(Delta0));
auto_Delta = eig(Delta);

det_Delta = calculateDet6x6(Delta);
detD_Delta = matlabFunction(det_Delta, 'vars', {[alfa,alfa_dot,beta,beta_dot]});
solD = fsolve(det_Delta, [0 0 0 0]);

assume(alfa >= 0 & alfa < 2*pi)
assume(beta >= 0 & x < 2*pi)

eq = det_Delta == 0;
sol_Det = solve(eq,[alfa, alfa_dot, beta, beta_dot],ReturnConditions=true);

non_zero = isAlways(det_Delta ~= 0); % Verifica se l'espressione non si annulla mai
if non_zero
    disp('Il sistema è controllabile in ogni punto');
else
    disp('Il sistema non è conbtrollabile ovunque');
end

% for q1 = 0:0.1:2*pi
%     for q2 = -2:0.1:2
%         for q3 = 0:0.1:2*pi
%             for q4 = -2:0.1:2
%                 Delta_sub = Delta_sym([q1,q2,q3,q4]);
%                 if rank(Delta_sub)<6
%                     disp("[alfa,alfa_dot,beta,beta_dot]: " + [q1,q2,q3,q4]);
%                     disp("Rango di Delta: " + rank(Delta_sub));
%                 end
%             end
%         end
%     end
% end


