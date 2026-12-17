%% 1) Campo vettoriale (esempio: sostituisci f1,f2 con le tue)
f1 = @(x1,x2) x2;
f2 = @(x1,x2) -x1 + (1 -x1^2)*x2;

[x1g,x2g] = meshgrid(linspace(-3,3,25), linspace(-3,3,25));
dx1 = f1(x1g,x2g);
dx2 = f2(x1g,x2g);

r = pi * sqrt(2);
alpha = 0;
num_step = 500;
dalpha = 2*pi/num_step;
init_point = [0;0];

figure; hold on; grid on; axis equal
% quiver(x1g,x2g,dx1,dx2,'AutoScale','on')
xlabel('x_1'); ylabel('x_2');
title('Unicycle');


for i = 1 : num_step

    init_point(1) = r*cos(alpha);
    init_point(2) = r*sin(alpha);
    % init_point(1) = pi-0.1;
    % init_point(2) = -pi+0.1;
    out = sim('RAS_inversione');
    %% 2) Estrai la traiettoria da Simulink e disegnala in rosso
    % Caso tipico: x1.out e x2.out sono timeseries
    x1_traj = out.x1.Data;
    x2_traj = out.x2.Data;
    plot(x1_traj, x2_traj, 'r', 'LineWidth', 1)
    
    % (opzionale) evidenzia inizio e fine
    plot(x1_traj(1),  x2_traj(1),  'ro', 'MarkerFaceColor','r')
    plot(x1_traj(end),x2_traj(end),'rx', 'LineWidth', 2)
    
    alpha = alpha + dalpha;

end