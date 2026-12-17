% calcolo matrice M

% calcolo distanza centro di massa_i - Odh_i frame{i}

d_cm1 = [0;l1/2;0];
d_cm2 = [-l2/2; 0; 0];
d_cm3 = [0; 0; l3/2];
d_cm4 = [0; l4/2; 0];
d_cm5 = [0; 0; l5/2];
d_cm6 = [0; 0; -l6/2];

d_cm = [d_cm1, d_cm2, d_cm3, d_cm4, d_cm5, d_cm6];

% calcolo matrici principali inerzia del link i-esimo

I_cm = cell(6);

I_cm{1} = compute_bar_inertia_matrix(l1,m1,false);
I_cm{2} = compute_bar_inertia_matrix(l2,m2,false);
I_cm{3} = compute_bar_inertia_matrix(l3,m3,false);
I_cm{4} = compute_bar_inertia_matrix(l4,m4,false);
I_cm{5} = compute_bar_inertia_matrix(l5,m5,false);
I_cm{6} = compute_bar_inertia_matrix(l6,m6,true);

% calcolo matrici di rotazione da frame{i} a cdm_i esimo

R_cm = cell(6);

R_cm{1} = [1 0 0; 0 0 1; 0 -1 0];

R_cm{2} = [0 0 1; -1 0 0; 0 -1 0];

R_cm{3} = eye(3);

R_cm{4} = [1 0 0; 0 0 1; 0 -1 0];

R_cm{5} = eye(3);

R_cm{6} = eye(3);


%calcolo le posizioni del vettore O_iC_i scritte rispetto al frame 0

p = cell(6);
Jv = cell(6);
Jw = cell(6);
B_dyn = cell(6);

for i = 1 : 6

    disp(i);
    
    p{i} = simplify(Ta{i}(1:3,1:3) * d_cm(:,i));
    disp(1);

    Jv{i} = [J_geom(1:3,1:i),zeros(3,6-i)];
    disp(2);

    Jw{i} = [J_geom(4:6,1:i),zeros(3,6-i)];
    disp(3);

    Ki = simplify(simplify(Jv{i}) - simplify(simplify(hat(p{i})) * simplify(Jw{i})));
    disp(4);

    Wi = simplify((R_cm{i} * (Ta{i}(1:3,1:3))'* Jw{i}));
    disp(5);

    B_dyn{i} = simplify(simplify(Ki'* Mass(i) * Ki) + simplify(Wi' * I_cm{i} * Wi));
    disp(6);

end

M = zeros(6,6);

for i = 1:6
    M = M + simplify(B_dyn{i});
end
