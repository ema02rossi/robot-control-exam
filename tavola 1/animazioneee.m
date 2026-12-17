% animazione
dt  =  0.01;

f = figure;
f.WindowState = 'maximized';

% Getting Vectors from Sim
xi_des_t = out.xi_des_t.Data;
xi_t = out.xi_t.Data;
tout = out.tout;

% resampling data at dt
time  =  0 : dt : tout(end);
xi_des_animation  =  zeros(size(xi_des_t,1),size(time,2));
xi_animation  =  zeros(size(xi_t,1),size(time,2));
for i  =  1 : size(time,2)
    [d, ix]  =  min(abs(tout-time(i)));
    xi_des_animation(:,i)  =  xi_des_t(:, ix);
    xi_animation(:,i) = xi_t(:,ix);
end

%% --- ANIMAZIONE 3D (desired vs actual) ---

% Se i vettori sono 6xN, prendo solo xyz = righe 1:3
Pdes = xi_des_animation(1:3, :);
Pact = xi_animation(1:3, :);

N = size(time, 2);

trailLength = 500;     % lunghezza scia (campioni)
realTimeFactor = 0.5;    % 1=tempo reale, >1 più veloce

% Limiti assi (su entrambe le traiettorie)
allP = [Pdes Pact];
xmin = min(allP(1,:)); xmax = max(allP(1,:));
ymin = min(allP(2,:)); ymax = max(allP(2,:));
zmin = min(allP(3,:)); zmax = max(allP(3,:));

pad = 0.05;
dx = xmax-xmin; if dx==0, dx=1; end
dy = ymax-ymin; if dy==0, dy=1; end
dz = zmax-zmin; if dz==0, dz=1; end

ax = axes(f);
hold(ax, "on"); grid(ax, "on");
xlabel(ax, "x"); ylabel(ax, "y"); zlabel(ax, "z");
view(ax, 3); axis(ax, "vis3d");

xlim(ax, [xmin-pad*dx, xmax+pad*dx]);
ylim(ax, [ymin-pad*dy, ymax+pad*dy]);
zlim(ax, [zmin-pad*dz, zmax+pad*dz]);
% 
% % traiettorie complete: desired rosso, actual blu
% plot3(ax, Pdes(1,:), Pdes(2,:), Pdes(3,:), "-", "Color", [1 0 0], "LineWidth", 1.5);  % rosso
% plot3(ax, Pact(1,:), Pact(2,:), Pact(3,:), "-", "Color", [0 0 1], "LineWidth", 1.5); % blu

% Scie (animatedline) + punti correnti
trailDes = animatedline(ax, "LineWidth", 2, "Color", [1 0 0]); % rosso
trailAct = animatedline(ax, "LineWidth", 2, "Color", [0 0 1]); % blu


ptDes = plot3(ax, Pdes(1,1), Pdes(2,1), Pdes(3,1), "o", ...
    "MarkerSize", 14, "LineWidth", 2.5, ...
    "MarkerEdgeColor", [1 0 0], "MarkerFaceColor", [1 0.4 0.4]);

ptAct = plot3(ax, Pact(1,1), Pact(2,1), Pact(3,1), "s", ...
    "MarkerSize", 14, "LineWidth", 2.5, ...
    "MarkerEdgeColor", [0 0 1], "MarkerFaceColor", [0.4 0.4 1]);


legend(ax, [ptDes, ptAct], {"desired", "actual"}, "Location", "best");

% Animazione
for k = 1:N
    % aggiorna scie
    addpoints(trailDes, Pdes(1,k), Pdes(2,k), Pdes(3,k));
    addpoints(trailAct, Pact(1,k), Pact(2,k), Pact(3,k));

    % limita lunghezza scia
    if k > trailLength
        k0 = k - trailLength + 1;

        clearpoints(trailDes);
        addpoints(trailDes, Pdes(1,k0:k), Pdes(2,k0:k), Pdes(3,k0:k));

        clearpoints(trailAct);
        addpoints(trailAct, Pact(1,k0:k), Pact(2,k0:k), Pact(3,k0:k));
    end

    % aggiorna marker punti correnti
    set(ptDes, "XData", Pdes(1,k), "YData", Pdes(2,k), "ZData", Pdes(3,k));
    set(ptAct, "XData", Pact(1,k), "YData", Pact(2,k), "ZData", Pact(3,k));

    drawnow limitrate;

    % pausa per dare "velocità" all'animazione
    if k < N
        pause(dt / realTimeFactor);
    end

    % se chiudi la figura, esci
    if ~isvalid(f)
        break;
    end
end
