function compare_animations(out,state0)
dt = 0.01;

q    = out.q.Data;
q_d  = out.q_d.Data;
tout = out.tout;

% Resampling (uguale alla tua logica)
time = 0:dt:tout(end);

q_pp    = zeros(size(q,1), numel(time));
traj_pp = zeros(size(q_d,1), numel(time));

for k = 1:numel(time)
    [~, ix] = min(abs(tout - time(k)));
    q_pp(:,k)    = q(:,ix);
    traj_pp(:,k) = q_d(:,ix);
end

N = size(q_pp,2);

fig = figure('Name','Animazioni in contemporanea','NumberTitle','off');
fig.WindowState = 'maximized';

t = tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');

axTop = nexttile(t,1);
axBot = nexttile(t,2);

rho = 0.3;         % come nel tuo primo file
l   = 0.1;         % come nel tuo secondo file
l0  = 1;           % <<< IMPORTANT: nel tuo codice "l0" non è definito
                   % metti qui il valore giusto (o sostituisci con quello che intendevi)

h1 = anim1_init(axTop, q_pp, rho);
h2 = anim2_init(axBot, l, l0, state0);

for i = 1:N
    anim1_step(h1, q_pp, i, rho);
    anim2_step(h2, q_pp, i, l, l0);

    drawnow limitrate
    pause(dt);
end
end

%% animazione biciclo
function h = anim1_init(ax, q_pp, rho)

axes(ax);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
title(ax,'unicycle motion (1)');

% Oggetti creati UNA VOLTA:
h.Path = line(ax, [-100 100], [0 0], 'LineStyle','--','Color','g','LineWidth',3);

h.Traj = plot(ax, q_pp(1,1), q_pp(2,1), 'LineStyle','-', 'Color',[0.2 .7 .5], 'LineWidth',4);

h.Body = rectangle(ax, 'Position',[q_pp(1,1)-rho/2, q_pp(2,1)-rho/2, rho, rho], ...
                   'Curvature',[1,1],'EdgeColor','b','LineWidth',5);

h.Heading = line(ax, ...
    [q_pp(1,1), q_pp(1,1) + rho*cos(q_pp(3,1))], ...
    [q_pp(2,1), q_pp(2,1) + rho*sin(q_pp(3,1))], ...
    'LineStyle','-','Color','b','LineWidth',5);

% limiti iniziali
axis(ax, [q_pp(1,1)-2 q_pp(1,1)+2 q_pp(2,1)-2 q_pp(2,1)+2]);
end

function anim1_step(h, q_pp, i, rho)

% traiettoria (aggiorno dati)
set(h.Traj, 'XData', q_pp(1,1:i), 'YData', q_pp(2,1:i));

% corpo (rectangle)
set(h.Body, 'Position', [q_pp(1,i)-rho/2, q_pp(2,i)-rho/2, rho, rho]);

% heading line
set(h.Heading, ...
    'XData', [q_pp(1,i), q_pp(1,i) + rho*cos(q_pp(3,i))], ...
    'YData', [q_pp(2,i), q_pp(2,i) + rho*sin(q_pp(3,i))]);

% camera che segue il robot (come facevi tu)
ax = ancestor(h.Traj,'axes');
axis(ax, [q_pp(1,i)-2 q_pp(1,i)+2 q_pp(2,i)-2 q_pp(2,i)+2]);
end

%% animazione barra
function h = anim2_init(ax, l, l0, state0)

axes(ax);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
title(ax,'unicycle motion (2)');

% Rettangolo base (fisso)
h.Base = rectangle(ax, 'Position',[-1 -1 2 2], 'FaceColor','none','EdgeColor','red');

% Barra (linea poligonale chiusa)
alpha = state0(4);
[Xrot, Yrot] = bar_rotated(alpha, l, l0);

h.Bar = line(ax, [Xrot Xrot(1)], [Yrot Yrot(1)], ...
    'LineStyle','-','Color','b','LineWidth',0.5);

end

function anim2_step(h, q_pp, i, l, l0)

alpha = q_pp(4,i);  % come nel tuo secondo file

[Xrot, Yrot] = bar_rotated(alpha, l, l0);

set(h.Bar, 'XData', [Xrot Xrot(1)], 'YData', [Yrot Yrot(1)]);
end

function [Xrot, Yrot] = bar_rotated(alpha, l, l0)
X = [-l/2,  l/2,  l/2,  -l/2];
Y = [-l/2, -l/2,  5*l0 - l/2, 5*l0 - l/2];

Xrot =  X*cos(alpha) + Y*sin(alpha);
Yrot = -X*sin(alpha) + Y*cos(alpha);
end