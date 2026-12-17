r = 0.01;
alpha = 0;
phi = pi/2;
num_step = 5;
dalpha = 2*pi/num_step;
dphi = pi/(2*num_step);

init_point = [0;0;0];

figure; hold on; grid on
xlabel('x_1'); ylabel('x_2'); zlabel('x_3');
title('Traiettorie 3D da Simulink')
axis equal
view(3)
axis vis3d

for i = 1:num_step

    for j= 1:num_step

        init_point(1) = r*cos(phi)*cos(alpha);
        init_point(2) = r*cos(phi)*sin(alpha);
        init_point(3) = r*sin(phi);

      %   plot3(init_point(1), init_point(2), init_point(3), ...
      % 'ro', 'MarkerFaceColor','r', 'MarkerSize',8)
    
        % Assicurati che Simulink legga init_point dal workspace (base o model workspace)
        out = sim('pendolo_inverso_controllato_sim');


        x1_traj = out.x1.Data;
        x2_traj = out.x2.Data;
        x3_traj = out.x3.Data;

        % se per caso sono Nx1x1 o simili
        x1_traj = squeeze(x1_traj);
        x2_traj = squeeze(x2_traj);
        x3_traj = squeeze(x3_traj);

        plot3(x1_traj, x2_traj, x3_traj, 'r', 'LineWidth', 1)

        % inizio/fine
        plot3(x1_traj(1),  x2_traj(1),  x3_traj(1),  'ro', 'MarkerFaceColor','b')
        plot3(x1_traj(end),x2_traj(end),x3_traj(end),'ro', 'MarkerFaceColor', 'g')
    
        alpha = alpha + dalpha;
    end

    phi = phi + dphi;
end