%% calcolo G matrice di gravità


g = [0; 0; -9.81]; %[ms-2]

massa_tot = sum(Mass);

p_cdm = zeros(3,1);

for i = 1 : 6
    OoOi = Ta{i}(1:3,end);
    p_cdm = p_cdm + Mass(i) * (OoOi + p{i}) / massa_tot;
end

U_pot =  g' * p_cdm;

G = sym(zeros(6,1));

for i = 1 : 6
    G(i) = - diff(U_pot,q(i));
end