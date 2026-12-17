function J = calcola_jacobiano_geometrico(Ta,l,P)
%t = array containg the sequence type of joints ('r' rotoidal and 'p' prismatic)
%P = vector in the end-effector frame carachterizing the point of interest

J = sym(zeros(6,numel(Ta)));

for i=1:numel(Ta)
    if i==1
        zim1 = sym([0;0;1]);
        Pim1 = sym([0;0;0]);
    else
        zim1 = Ta{i-1}(1:3,3);
        Pim1 = Ta{i-1}(1:3,4);
    end

    if strcmp(l(i),'r')
        J(:,i) = [cross(zim1, (P-Pim1)); zim1];

    elseif strcmp(l(i),'p')
        bottom = sym([0;0;0]);
        disp(bottom)
        disp([zim1; bottom])
        J(:,i) = [zim1; bottom];
    end
end