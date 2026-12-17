clear all; %clf; 
format compact;
% Ns=2; ff=@r_vanderpol; % This is a function handle to a 2D example  
% Ns=2; ff=@Non_GAS; % This is a function handle to a 2D example  
Ns=3; ff=@three_d_example; % This is a function handle to a 3D example
% Ns=6; ff=@Pendolo_Inverso_Controllato;

%% Find linearized model
% %Symbolic n-dimensional state
x=sym("x",[Ns,1]); 
ffsym=ff(x); % This is a symbolic version of the dynamics
Ax=jacobian(ffsym,x); % This is the Jacobian J(x)  
Af=eval(subs(Ax,x,zeros(size(x)))); % This is J(0), the approximate linearization
% at the origin
if(max(real(eig(Af))) >= 0), disp('The RAS estimation method is not applicable'); return; end
%% Compute inner RAS approximations
Ne=1; % Number of ellipsoids within RAS
Np=1000; %[10^(1.5*Ns)]; % Number of random points to be checked on the boundary
R=zeros(Ne,1); %Initialize vector of level values R_i 
P=zeros(Ns,Ns,Ne); %Initialize 3d matrix of Lyapunov matrices P_i .
Bp=zeros(Ns,Np,Ne);%Initialize 3d matrix of Boundary points Bp_i;
i=1; %Initialize ellipsoid counter
while i<=Ne
    % Evaluate a list of Np points on largest ellipsoid x'*P_i*x=R_i within RAS
    [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound(Ns,ff,Af,Np);
    if ok == 1 % if Bp is in RAS
        i=i+1;
    elseif ok==0
        % do not increase counter, discard ellipsoid
    end
end
%% Uncomment these lines to plot inner ellipsoids
% if Ns==2
%     plot(Bp(1,:),Bp(2,:),'g.'), hold on 
%     plot(Bp(1,:),0*Bp(2,:),'g.'), hold on 
%     % plot understands to go over the third index
% elseif Ns==3
%     plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on % plot understands to go over the third index
%     plot(Bp(1,:),Bp(2,:),'y.'), hold on % plot understands to go over the third index
% else
%     disp('sorry no plot in more than 3d')
% end
% end
%% Uncomment these lines to Compute envelope of ellipsoids
% BBp=[]; % Initialize vector of boundary envelope points
% Rvec=zeros(Ne,1); % Initialize vector of residuals Rvec(i)= x'*P_i*x-R_i
% for je=1:Ne
%     for jp=1:Np
%         z=Bp(:,jp,je); % one point on the boundary of the je-th ellipsoid
%         for jek=1:Ne
%             Rvec(jek,1)= z'*P(:,:,jek)*z-R(jek); 
%             % if this is < 0, the point is internal to the jek-th ellipsoid
%         end
%            if sum(Rvec<-1e-4)==0 % if point is not inside any ellipsoid 
%                BBp=[BBp,z]; % then it belongs to the envelope
%            end
%     end
% end
%% Uncomment these lines to Plot Boundary Envelope
% if Ns==2
%     plot(BBp(1,:),BBp(2,:),'r.'), hold on 
%     plot(BBp(1,:),0*BBp(2,:),'r.'), hold on 
% elseif Ns==3
%     plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
% else
%     disp('Plotting only first 3 components')
%     plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
% end
%% DEFINE Box limits in the form Abox*x-bbox<0
%% Create inner box in principal coordinates
 Abox= eye(Ns,Ns); Abox= [Abox;-Abox]; % Limits in principal coordinates
 bsup = ones(Ns,1); binf = -ones(Ns,1);% Upper and lower limits 
 bbox= 0.1*[bsup;-binf]; %Box limits 
%% Create inner box as random set of linear constraints with parallel faces
% Abox= abs(randn(Ns,Ns)); Abox= [Abox;-Abox];
% bsup = 0.75*abs(randn(Ns,1)); binf = -1*bsup;
% bbox= [bsup;-binf];
%% Compute envelope of ellipsoids
BBp=[]; % Initialize vector of boundary envelope points
Rvec=zeros(Ne,1); % Initialize vector of residuals Rvec(i)= x'*P_i*x-R_i
Bp_is_in_box=0; %Initialize flag (logical value)  
for je=1:Ne
    for jp=1:Np
        z=Bp(:,jp,je); % one point on the boundary of the je-th ellipsoid
        for jek=1:Ne
            Rvec(jek,1)= z'*P(:,:,jek)*z-R(jek); 
            % if this is < 0, the point is internal to the jek-th ellipsoid
        end
           if sum(Rvec<-1e-4)==0 % if point is not inside any ellipsoid 
               BBp=[BBp,z]; % then it belongs to the envelope
               if isinBox(z, Abox,bbox) % If the envelope has point within bounds
                   Bp_is_in_box=1; % set flag to 1
               end
           end
    end
end
%% Plot Boundary Envelope
if Ns==2
    plot(BBp(1,:),BBp(2,:),'r.'), hold on 
    plot(BBp(1,:),0*BBp(2,:),'r.'), hold on 
elseif Ns==3
    plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
    plot(BBp(1,:),BBp(2,:),'k.'), hold on % plot understands to go over the third index
else
    disp('Plotting only first 3 components')
    plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
end
if Bp_is_in_box==0
    disp('The box is within the RAS')
else
    disp('The box may not be within the RAS')
end
%% Plot the Box of Initial Conditions
Plot_Boxes(Ns, Abox, bbox,'blue');
%% Draws a number of trajectories
% Autoplot_ODE23: script per lanciare simulazioni random (sistemi in dim. 2 o 3)
%clf; 
hold on;  
Xx=[];
% Compute the vertices of the box 
% (same algorithm as in PlotBoxes.m)
%% Compute the vertices of A x -b <= 0
v=nchoosek((1:size(Abox,1)),Ns)'; % All combinations of constraints
Zb=[];
for i=1:size(v,2)
    if rank(Abox(v(:,i),:)) == Ns
        % Only keep vertices which satisfy constraints
        zb = inv(Abox(v(:,i),:))*bbox(v(:,i),:);
        if sum(Abox*zb-bbox > 1e-4) == 0
            Zb=[Zb, zb]; 
        end
    end
end
%% Uncomment these lines to plot trajectories from box vertices
for i=1:size(Zb,2)
%     x_0= 0.2e0*(rand(Ns,1)-0.5);
x_0= Zb(:,i);
%[t,x]=ode23(@r_vanderpol_23, [0, 6], x_0);
% [t,x]=ode23(@Non_GAS_23, [0, 6], x_0);
[t,x]=ode23(@three_d_example_23, [0, 6], x_0);
% [t,x]=ode23(@Pendolo_Inverso_Controllato_23, [0,30],x_0);
    if Ns==2
        plot(x(:,1), x(:,2),'LineWidth',2); hold on
    elseif Ns==3
        plot3(x(:,1), x(:,2), x(:,3),'*g','LineWidth',2); hold on
    else
    plot3(x(:,1), x(:,2), x(:,3),'LineWidth',2); hold on
    end
end
grid
hold off






