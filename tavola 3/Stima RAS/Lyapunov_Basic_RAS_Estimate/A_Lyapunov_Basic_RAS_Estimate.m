%% Basic RAS Estimate with Random Points on Boundary
% Main script to check RAS approximations.
% Finds largest invariant set for a number of quadratic Lyapunov functions 

% (tip: run and advance by sections)

clear all; clf; close all; 
format compact;
% The system dynamics xdot = f are described in an external function
% Notice that the function f must be in the form f(x)
% to use symbolic Jacobian derivation.
% The form f(t,x) is required instead by ODE23 integration method. 
% Two distinct Matlab functions are used (could be improved)  

% This is a function handle to a 2D example (Reverse Van Der Pol) 
% Ns=2; ff=@r_vanderpol; ff_23=@r_vanderpol_23;
% Ns=2; ff=@Non_GAS; ff_23=@Non_GAS_23;
Ns=2; ff=@Unicycle_Path_Lin_Ctrl; ff_23=@Unicycle_Path_Lin_Ctrl_23;
% Ns=2; ff=@Unicycle_Path_Lyap_Ctrl; ff_23=@Unicycle_Path_Lyap_Ctrl_23;

% This is a function handle to a 3D example  
% Ns=3; ff=@three_d_example; ff_23=@three_d_example_23; 
% This is a function handle to a 6D example
% Ns=6; ff=@Pendolo_Inverso_Controllato; ff_23=@Pendolo_Inverso_Controllato_23;

%% Find linearized model
% %Symbolic n-dimensional state
% x=sym("x",[Ns,1]); 
% ffsym=ff(x); % This is a symbolic version of the dynamics
% Ax=jacobian(ffsym,x); % This is the Jacobian J(x)  
% 
x=sym("x",[Ns,1]); 
ffsym=ff(x); % This is a symbolic version of the dynamics
%ffsym=subs(ffsym,pi,1); %use this if a sinc(x) is used in 
Ax=jacobian(ffsym,x); % This is the Jacobian J(x)


% These 2 lines work also when a limit is needed, e.g. a sinc(x) in f(x)
Af_sym=limit(limit(Ax,x(1),0),x(2),0); % This is J(0), the approximate linearization at the origin
Af=double(Af_sym); % transform a symbolic variable in number 

% The above works for 2D systems; can be extended to 3D etc. by nesting
% more limits. However, if limits are not needed, then this line works well
% Af=eval(subs(Ax,x,zeros(size(x)))); % This is J(0), the approximate linearization at the origin

if(max(real(eig(Af))) >= 0), disp('Not Asymptotically stable linear approximation. The RAS estimation method is not applicable'); return; end
%% Compute inner RAS approximations
Ne=20; % Number of ellipsoids attempted to find RAS estimate
Np=500; %[10^(1.5*Ns)]; % Number of random points to be checked on the boundary
R=zeros(Ne,1); %Initialize vector of level values R_i 
P=zeros(Ns,Ns,Ne); %Initialize 3d matrix of Lyapunov matrices P_i.
Bp=zeros(Ns,Np,Ne);%Initialize 3d matrix of Boundary points Bp_i;
i=1; %Initialize ellipsoid counter
while i<=Ne
    % For each ellipsoid family, evaluate a list of Np points 
    % on largest ellipsoid x'*P_i*x=R_i within RAS
    [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound(Ns,ff,Af_sym,Np);
    if ok == 1 % if Bp is in RAS
        i=i+1;
    elseif ok==0
        % do not increase counter, discard ellipsoid
    end
end
%% Uncomment these lines to plot inner ellipsoids
if Ns==2
    plot(Bp(1,:),Bp(2,:),'g.'), hold on
    % plot understands to go over the third index
elseif Ns==3
    plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on 
    % plot understands to go over the third index
else
    figure(1); title('First 3 components')
    plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on 
    figure(2); title('Last 3 components')
    plot3(Bp(size(Bp,1)-2,:), Bp(size(Bp,1)-1,:), Bp(size(Bp,1),:),'g.'), hold on 
end
movegui(gcf, 'onscreen'); 

%% Uncomment these lines to Compute envelope of ellipsoids
BBp=[]; % Initialize vector of boundary envelope points
Rvec=zeros(Ne,1); % Initialize vector of residuals Rvec(i)= x'*P_i*x-R_i
for je=1:Ne
    for jp=1:Np
        z=Bp(:,jp,je); % one point on the boundary of the je-th ellipsoid
        for jek=1:Ne
            Rvec(jek,1)= z'*P(:,:,jek)*z-R(jek); 
            % if this is < 0, the point is internal to the jek-th ellipsoid
        end
           if sum(Rvec<-1e-4)==0 % if point is not inside any ellipsoid 
               BBp=[BBp,z]; % then it belongs to the envelope
           end
    end
end
%% Uncomment these lines to Plot Boundary Envelope
if Ns==2
    plot(BBp(1,:),BBp(2,:),'r.'), hold on
elseif Ns==3
    plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
else
    % If Ns >3, plot something (reasonable for Ns=6)
    figure(1); title('First 3 components')
    plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
    figure(2); title('Last 3 components')
    plot3(BBp(size(BBp,1)-2,:), BBp(size(BBp,1)-1,:), BBp(size(BBp,1),:),'r.'), hold on 
end
    movegui(gcf, 'onscreen');  

%% Illustration and Simulations
% Uncomment to draw a number of trajectories
hold on;  
Xx=10e0*(rand(Ns,30)-0.5); %Some 30 random initial conditions 
for i=1:size(Xx,2)
[t,x]=ode23(ff_23, [0, 6], Xx(:,i));
if Ns==2
        plot(x(:,1), x(:,2),'','LineWidth',1); hold on
    elseif Ns==3
        plot3(x(:,1), x(:,2), x(:,3),'','LineWidth',1); hold on
    else
    figure(1); plot3(x(:,1), x(:,2), x(:,3),'-.','LineWidth',1); hold on
    figure(2); plot3(x(:,4), x(:,5), x(:,6),'-.','LineWidth',1); hold on
    end
end
movegui(gcf, 'onscreen');

%% Set the axes
figure(1); grid; scale=1; xlim(scale*[-1,1]); ylim(scale*[-1,1]); zlim(scale*[-1, 1]);
if Ns>3 
figure(2); grid; scale=1; xlim(scale*[-1,1]); ylim(scale*[-1,1]); zlim(scale*[-1, 1]);
end
print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\Stima_RAS_Non_GAS','-dpdf','-fillpage')
% print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\Stima_RAS_Rev_Vanderpol','-dpdf','-fillpage')

% xo = [-2.4587 -1.3294]';
% [t,x]=ode23(ff_23, [0, 60],  xo); plot(x(:,1), x(:,2),'*','LineWidth',1);
% vdot=2*xo'*P*ff(xo);
%  vdot =
%     2.5860
