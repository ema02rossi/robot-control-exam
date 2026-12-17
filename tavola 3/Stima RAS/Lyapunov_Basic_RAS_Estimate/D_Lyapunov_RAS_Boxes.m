%% Lyapunov RAS Box Check
% Main script to check RAS approximations.
% Finds larger invariant set within given outer box
% and checks whether a given inner box  is inside it.
clear all; close all; format compact;
% The system dynamics xdot = f are described in an external function
% Notice that the function f must be in the form f(x)
% To use symbolic Jacobian derivation,
% The form f(t,x) is required instead by ODE23 integration method. 
% Two distinct Matlab functions are used (could be improved)  

% This is a function handle to a 2D example:  
% Ns=2; ff=@r_vanderpol; ff_23=@r_vanderpol_23;

 Ns=2; ff=@Unicycle_Path_Lin_Ctrl; ff_23=@Unicycle_Path_Lin_Ctrl_23;
% Ns=2; ff=@Unicycle_Path_Lyap_Ctrl; ff_23=@Unicycle_Path_Lyap_Ctrl_23;

% Ns=2; ff=@Non_GAS; ff_23=@Non_GAS_23;
% This is a function handle to a 3D example  
% Ns=3; ff=@three_d_example; ff_23=@three_d_example_23; 
% This is a function handle to a 6D example
% Ns=6; ff=@Pendolo_Inverso_Controllato; ff_23=@Pendolo_Inverso_Controllato_23;

%% DEFINE Box limits in the form Abox*x-bbox<0
% Create inner box in principal coordinates
 Abox= eye(Ns,Ns); Abox= [Abox;-Abox]; % Limits in principal coordinates
 bsup = ones(Ns,1); binf = -bsup;% Upper and lower limits 
 bbox= 0.76*[bsup;-binf]; %Box limits 
% Create inner box as random set of linear constraints with parallel faces
% Abox= abs(randn(Ns,Ns)); Abox= [Abox;-Abox];
% bsup = 0.75*abs(randn(Ns,1)); binf = -1*bsup;
% bbox= [bsup;-binf];
% Create outer box in principal coordinates
Abox_out= eye(Ns,Ns); Abox_out= [Abox_out;-Abox_out]; % Limits in principal coordinates
bsup_out = ones(Ns,1); binf_out = -bsup_out;% Upper and lower limits
bbox_out= 1.5*[bsup_out;-binf_out]; %Box limits
% Create outer box as random set of linear constraints with parallel faces
% Abox_out= abs(randn(Ns,Ns)); Abox_out= [Abox_out;-Abox_out];
% bsup_out = 0.75*abs(randn(Ns,1)); binf_out = -1*bsup_out;
% bbox_out= [bsup_out;-binf_out];
% Create outer box (omothetic to inner box for simplicity)
% Abox_out=Abox; bbox_out=2*bbox;
%% Find linearized model
% %Symbolic n-dimensional state
x=sym("x",[Ns,1]); 
ffsym=ff(x); % This is a symbolic version of the dynamics
Ax=jacobian(ffsym,x); % This is the Jacobian J(x)  

% Use these 2 lines for 2D systems. Works also where a limit is needed, e.g. a sinc(x) in f(x)
Af=limit(limit(Ax,x(1),0),x(2),0); % This is J(0), the approximate linearization at the origin
Af=eval(Af); % transfomr a symbolic variable in number 

% Use this line for Ns>2 to avoid sequence of nested limits
% Af=eval(subs(Ax,x,zeros(size(x)))); % This is J(0), the approximate linearization a tthe origin

if(max(real(eig(Af))) >= 0), disp('The RAS estimation method is not applicable'); end
%% Compute inner RAS approximations
Ne=25; % Number of ellipsoids within RAS
Np=1000; %[10^(1.5*Ns)]; % Number of random points to be checked on the boundary
R=zeros(Ne,1); %Initialize vector of level values R_i 
P=zeros(Ns,Ns,Ne); %Initialize 3d matrix of Lyapunov matrices P_i .
Bp=zeros(Ns,Np,Ne);%Initialize 3d matrix of Boundary points Bp_i;
i=1; %Initialize ellipsoid counter
while i<=Ne
    % Evaluate a list of Np points on largest ellipsoid x'*P_i*x=R_i within RAS
    [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound_out(Ns,ff,Af,Np,Abox_out,bbox_out);
%     [R(i),P(:,:,i),Bp(:,:,i),ok]= RAS_region_bound(Ns,ff,Af,Np);
    if ok == 1 % if Bp is in RAS
        i=i+1;
    elseif ok==0
        % do not increase counter, discard ellipsoid
    end
end
%% Uncomment these lines to plot inner ellipsoids
% if Ns==2
%     plot(Bp(1,:),Bp(2,:),'g.'), hold on 
%     % plot understands to go over the third index
% elseif Ns==3
%     plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on 
%     % plot understands to go over the third index
% else
%     figure(1); title('First 3 components')
%     plot3(Bp(1,:),Bp(2,:),Bp(3,:),'g.'), hold on 
%     figure(2); title('Last 3 components')
%     plot3(Bp(size(Bp,1)-2,:), Bp(size(Bp,1)-1,:), Bp(size(Bp,1),:),'g.'), hold on 
% end
% movegui(gcf, 'onscreen'); % fix Matlab Figure bug  

%% Uncomment these lines to Compute envelope of ellipsoids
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
%% OLD Compute envelope of ellipsoids
% BBp=[]; % Initialize vector of boundary envelope points
% Rvec=zeros(Ne,1); % Initialize vector of residuals Rvec(i)= x'*P_i*x-R_i
% Bp_is_in_box=0; %Initialize flag (logical value)  
% for je=1:Ne
%     for jp=1:Np
%         z=Bp(:,jp,je); % one point on the boundary of the je-th ellipsoid
%         for jek=1:Ne
%             Rvec(jek,1)= z'*P(:,:,jek)*z-R(jek); 
%             % if this is < 0, the point is internal to the jek-th ellipsoid
%         end
%            if sum(Rvec<-1e-4)==0 % if point is not inside any ellipsoid 
%                BBp=[BBp,z]; % then it belongs to the envelope
%                if isinBox(z, Abox,bbox) % If the envelope has point within bounds
%                    Bp_is_in_box=1; % set flag to 1
%                end
%            end
%     end
% end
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
movegui(gcf, 'onscreen'); % fix Matlab Figure bug  

%% OLD Plot Boundary Envelope
% if Ns==2
%     plot(BBp(1,:),BBp(2,:),'r.'), hold on 
% elseif Ns==3
%     plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
% else
%     disp('Plotting only first 3 components')
%     plot3(BBp(1,:),BBp(2,:),BBp(3,:),'r.'), hold on 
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
BoxVx_are_in_RAS = 0; %Initialize flag to False
if max(min(Rbvx,[],2),[],1) < 0 
    BoxVx_are_in_RAS = 1; % Set flag to True
end 
% Check that boundary points are not within box
% and that box vertices are in RAS 
if Bp_is_in_box==0 && BoxVx_are_in_RAS==1 
    disp('The box is within the RAS')
else
    disp('The box may not be within the RAS')
end
%% OLD Check
% if Bp_is_in_box==0
%     disp('The box is within the RAS')
% else
%     disp('The box may not be within the RAS')
% end
%% Plot the In and Out Boxes 
Plot_Boxes(Ns, Abox_out, bbox_out,'green');
Plot_Boxes(Ns, Abox, bbox,'blue');
%% Draws a number of trajectories
% Autoplot_ODE23: script per lanciare simulazioni random (sistemi in dim. 2 o 3)
%clf; 
hold on;  
% Xx=[];
Nt=30; % Number of random initial conditions
RDiam=4*max(max(abs(BoxVx))); %3 times the radius of the InBox
for i=1:Nt
    x_0= RDiam*(rand(Ns,1)-0.5);
[t,x]=ode23(ff_23, [0, 6], x_0);
% [t,x]=ode23(@r_vanderpol_23, [0, 6], x_0);
% [t,x]=ode23(@Non_GAS_23, [0, 6], x_0);
% [t,x]=ode23(@three_d_example_23, [0, 6], x_0);
% [t,x]=ode23(@Pendolo_Inverso_Controllato_23, [0,30],x_0);
    if Ns==2
        plot(x(:,1), x(:,2)); hold on
    elseif Ns==3
        plot3(x(:,1), x(:,2), x(:,3)); hold on
    else
        figure(1);plot3(x(:,1), x(:,2), x(:,3)); hold on
        figure(2);plot(t,x(:,1),t,x(:,2),t,x(:,3)); hold on
    end
end
movegui(gcf, 'onscreen'); % fix Matlab Figure bug  

%% Set the axes
figure(1); grid; scale=3; xlim(scale*[-1,1]); ylim(scale*[-1,1]); zlim(scale*[-1, 1]);
if Ns>3 
figure(2); grid; scale=1; xlim(scale*[-1,1]); ylim(scale*[-1,1]); zlim(scale*[-1, 1]);
end
% print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\Rev_Vanderpol_RAS_Box_In_Out','-dpdf','-fillpage')
% print('C:\Users\Antonio Bicchi\Dropbox (workgroup)\BUREAU\DIDATTICA\DISPENSE\FdA\fda-dwg\Non_GAS_RAS_Box_In_Out','-dpdf','-fillpage')
