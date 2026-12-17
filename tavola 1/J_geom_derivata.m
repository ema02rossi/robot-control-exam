J_geom_dot = sym(zeros(6,6));

for i = 1:6
    for j = 1:6
        for k = 1:6
            J_geom_dot(i,j) = simplify(J_geom_dot(i,j) + diff(J_geom(i,j), q_symb(k))*dq_symb(k));
        end
    end
end
J_geom_dot = simplify(J_geom_dot);