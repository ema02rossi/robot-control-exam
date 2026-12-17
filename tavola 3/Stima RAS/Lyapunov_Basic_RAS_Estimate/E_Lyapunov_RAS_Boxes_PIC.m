%% Lyapunov RAS Box Check for the Controlled Inverted Pendulum
% Main script to check RAS approximations.
% Finds largest invariant set within given outer box
% and checks whether a given inner box  is inside it.
clear all; clf; close all; format compact;
Ns=6; ff=@Pendolo_Inverso_Controllato; ff_23=@Pendolo_Inverso_Controllato_23;
% Pendolo inverso senza variabile di traslazione del carrello (3 stati)
% con controllore a tre stati definito direttamente nella funzione
% simbolica (ff)

% LQR Controller Parameters (richiamati per comodità)
% Ar = [-8.1788, -7.2056, 0.8525;
%     4.0000, 0, 0;
%     0, 1.0000, 0];
% Br =[8; 0; 0];
Cr =[-2.7362, -1.2800, -0.1287]; % Usato per calcolo uscita = forza (vincolata) 
Dr = [0];

%% DEFINE Box limits in the form Abox*x-bbox<0
% Stato: x_dot, theta, theta_dot, xr1, xr2, xr3;
% Create inner box in principal coordinates
Abox= eye(Ns,Ns); Abox= [Abox;-Abox]; % Limits in principal coordinates
bsup=[0.1, 0.07, 0.1, .1e-1, .1e-1, .1e-1]'; binf=-bsup;
bbox= [bsup;-binf]; %Box limits
% Create outer box with constraint on Max Force (controller output) 
Abox_out= eye(Ns,Ns); Abox_out= [Abox_out;-Abox_out];
Abox_out= [Abox_out; zeros(1,3), Cr; zeros(1,3), -Cr]; % Adding two lines for max force constraint
bsup_out=[1, 0.5, 1, 10, 10, 10]'; b_inf_out=bsup_out;
Fmax=8; % no
% Fmax=10;  %ok
bbox_out=[bsup_out;b_inf_out; Fmax; Fmax]; % Adding two lines for max force constraint
%% Find linearized model
% Symbolic n-dimensional state
x=sym("x",[Ns,1]); 
ffsym=ff(x); % This is a symbolic version of the dynamics
Ax=jacobian(ffsym,x); % This is the Jacobian J(x)  
Af=eval(subs(Ax,x,zeros(size(x)))); % This is J(0), the approximate linearization
% at the origin (6x6)
if(max(real(eig(Af))) >= 0), disp('The RAS estimation method is not applicable'); end
%% Compute inner RAS approximations
Ne=25; % Number of ellipsoids within RAS
Np=2000; %[10^(1.5*Ns)]; % Number of random points to be checked on the boundary
R=zeros(Ne,1); %Initialize vector of level values R_i 
P=zeros(Ns,Ns,Ne); %Initialize 3d matrix of Lyapunov matrices P_i .
Bp=zeros(Ns,Np,Ne);%Initialize 3d matrix of Boundary points Bp_i;
i=1; %Initialize ellipsoid counter
while i<=Ne
    % Evaluate a list of Np points on largest ellipsoid x'*P_i*x=R_i within
    % both RAS & Outer Box
    [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound_out(Ns,ff,Af,Np,Abox_out,bbox_out);
%     [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound(Ns,ff,Af,Np);
    if ok == 1 % if Bp is in RAS
        i=i+1;
    elseif ok==0
        % do not increase counter, discard ellipsoid
    end
end
%% Uncomment these lines to plot inner ellipsoids
figure(1); title('First 3 components')
plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on
movegui(gcf, 'northwest'); % fix Matlab Figure bug
figure(2); title('Last 3 components')
plot3(Bp(size(Bp,1)-2,:), Bp(size(Bp,1)-1,:), Bp(size(Bp,1),:),'g.'), hold on
movegui(gcf, 'northeast'); % fix Matlab Figure bug

%% Uncomment these lines to Compute envelope of ellipsoids
%  Also compute a list of ellipsoids at the boundary
%  used to check if a given vertex is in or out the RAS estimate 
BBp=[]; % Initialize vector of boundary envelope points
Rvec=zeros(Ne,1); % Initialize vector of residuals Rvec(i)= x'*P_i*x-R_i
Bp_is_in_box=0; %Initialize flag to false  
BRs=zeros(Ne,1); %Initialize vector of level values R_i at boundary 
BPs=zeros(Ns,Ns,Ne); %Initialize 3d matrix of Lyapunov matrices P_i at boundary
for je=1:Ne
    Ell_is_boundary = 0; % Initialize flag for boundary ellipsoids
    for jp=1:Np
        z=Bp(:,jp,je); % one point on the boundary of the je-th ellipsoid
        for jek=1:Ne
            Rvec(jek,1)= z'*P(:,:,jek)*z-R(jek); 
            % if this is < 0, the point is internal to the jek-th ellipsoid
        end
           if sum(Rvec<-1e-4)==0 % if point is not inside any ellipsoid 
               BBp=[BBp,z]; % then it belongs to the envelope
               Ell_is_boundary = 1; % Sets flag to True for this ellipsoid
               % Uncomment next three lines to check whether 
               % envelope has points in inbox (hence inbox is not safe) 
               if isinBox(z, Abox,bbox) 
                   Bp_is_in_box=1; % set flag to True
               end
           end
    end
    if Ell_is_boundary == 1 
        BRs(je)=R(je);    % Set P and R of boundary ellipsoid aside 
        BPs(:,:,je)=P(:,:,je);
    end
end
Bindex=find(BRs); % Discard zeros
BRs=BRs(Bindex); %Vector of level values R_i at boundary 
BPs=BPs(:,:,Bindex); %3d matrix of Lyapunov matrices P_i at boundary

%% Uncomment these lines to Plot Boundary Envelope
% if Ns==2
%     plot(BBp(1,:),BBp(2,:),'r.'), grid, hold on 
% elseif Ns==3
%     plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), grid, hold on 
% else
    % If Ns >3, plot something (reasonable for Ns=6)
    fig=figure(1); movegui(fig, 'northwest'); 
    plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.');
    title('First 3 components'), grid, hold on 
    fig=figure(2); movegui(fig, 'northeast'); 
    plot3(BBp(size(BBp,1)-2,:), BBp(size(BBp,1)-1,:), BBp(size(BBp,1),:),'r.'), 
    title('Last 3 components'), grid, hold on 
% end
%% Uncomment to check whether box vertices are within RAS estimate
% Not strictly necessary. Avoids numerical problems 
% with tiny boxes where boundary points may not be sampled 
BoxVx=Box_Vertices(Ns, Abox, bbox); %find vertices
Neb=size(BRs,1); %Number of ellipsoids at boundary
Rbvx = zeros(size(BoxVx,2),Neb); % Initialize matrix of residuals
for jxx=1:size(BoxVx,2)
    z=BoxVx(:,jxx);
   for jek=1:Neb
       Rbvx(jxx,jek)= z'*BPs(:,:,jek)*z-BRs(jek);
       % if this is < 0, the vertex is internal to the jek-th boundary ellipsoid
   end
end
VxBad=find (min(Rbvx,[],2) > 0); %position of bad vertices
if VxBad 
    BoxVx_are_in_RAS = 1; % Set flag to True
else
    BoxVx_are_in_RAS = 0;
end
% BoxVx_are_in_RAS = 0; %Initialize flag to False
% if max(min(Rbvx,[],2),[],1) < 0 
%     BoxVx_are_in_RAS = 1; % Set flag to True
% end 
% Check that boundary points are not within box
% and that box vertices are in RAS 
if Bp_is_in_box==0 && BoxVx_are_in_RAS==1 
    disp('The box is within the RAS')
else
    disp('The box may not be within the RAS')
end

%% Plot the Box of Initial Conditions
Plot_Boxes(Ns, Abox, bbox,'blue');
%Plot_Boxes(Ns, Abox_out, bbox_out,'green');
figure(1)
xlim([-1.5*bbox_out(1),1.5*bbox_out(1)]); 
ylim([-1.5*bbox_out(2),1.5*bbox_out(2)]); 
zlim([-1.5*bbox_out(3),1.5*bbox_out(3)]);
labs = {'$$\dot{x}$$','$$\theta$$','$$\dot{\theta}$$', '$$F$$'};
xlabel(labs{1},'Interpreter','latex', 'FontSize', 12);
ylabel(labs{2},'Interpreter','latex', 'FontSize', 12);
zlabel(labs{3},'Interpreter','latex', 'FontSize', 12);
%print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\PIC_RAS_Box_In_1_3','-dpdf','-fillpage')
%print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\PIC_RAS_Box_In_Out_1_3_tmp','-dpdf','-fillpage')
figure(2); 
xlim([-1.5*bbox_out(4),1.5*bbox_out(4)]); 
ylim([-1.5*bbox_out(5),1.5*bbox_out(5)]); 
zlim([-1.5*bbox_out(6),1.5*bbox_out(6)]);
% print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\PIC_RAS_Box_In_4_6','-dpdf','-fillpage')
% print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\PIC_RAS_Box_In_Out_4_6_tmp','-dpdf','-fillpage')
%% Uncomment to draw trajectories from bad vertices
% Autoplot_ODE23: script per lanciare simulazioni random (sistemi in dim. 2 o 3)
% clf;
Nt=length(VxBad); % Number of random initial conditions
for i=1:Nt
    [t,x]=ode23(@Pendolo_Inverso_Controllato_23, [0,30],BoxVx(:,VxBad(i)));
    XX{i} = x;
    TT{i} = t;
end

%% Uncomment to draw a number of random trajectories
% Autoplot_ODE23: script per lanciare simulazioni random (sistemi in dim. 2 o 3)
% clf;
Nt=30; % Number of random initial conditions
RDiam=10*max(max(abs(BoxVx))); %1 times the radius of the InBox
X0= RDiam*(rand(Ns,Nt)-0.5);   
%X0=uniform_samples_in_box(Ns,Abox,bbox,Nsamples);
for i=1:Nt
    [t,x]=ode23(@Pendolo_Inverso_Controllato_23, [0,30],X0(:,i));
    XX{i} = x;
    TT{i} = t;
end
%% Uncomment to draw state and input plots
% Prepare figure handles for state and input plots
for i=1:4
    figs(i) = figure('Visible', 'off');
    ax(i) = axes('Parent', figs(i));
    hold(ax(i), 'on');
    movegui(figs(i), 'onscreen'); % fix Matlab Figure bug
end
ylabs = {'$$\dot{x}$$','$$\theta$$','$$\dot{\theta}$$', '$$F$$'};
if Nt> 0
    for i=1:length(XX)
        x = XX{i};
        t= TT{i};
        figure(1); % plots first 3 states simulated in Fig.1      
        plot3(x(:,1), x(:,2), x(:,3),'-.','LineWidth',2); hold on
        for jj=1:3
            plot(ax(jj),t,x(:,jj));
            yline(ax(jj),-bbox_out(jj),'--'); yline(ax(jj),bbox_out(jj),'--');
            ylabel(ax(jj),ylabs{jj},'Interpreter','latex', 'FontSize', 12)
        end
        plot(ax(end),t,Cr*x(:,4:end)'); hold on
        ylabel(ax(end),ylabs{4},'Interpreter','latex', 'FontSize', 12)
    end
    scale=1.5;
    xlim([-scale*bbox_out(1),scale*bbox_out(1)]);
    ylim([-scale*bbox_out(2),scale*bbox_out(2)]);
    zlim([-1.5*bbox_out(3),1.5*bbox_out(3)]);
    set(figs, 'Visible', 'on');
end
