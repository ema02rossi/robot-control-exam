% TMP WORKING SCRIPT
% Define Box
Ns=3;
%% DEFINE Box limits in the form Abox*x-bbox<0
%% Create box in principal coordinates
% Nc=Ns;
% Abox= eye(Ns,Ns); Abox= [Abox;-Abox]; % Limits in principal coordinates
% bsup = ones(Ns,1); binf = -ones(Ns,1);% Upper and lower limits 
% bbox= 0.3*[bsup;-binf]; %Box limits 
%% Create set of linear constraints with parallel faces
% Abox= abs(randn(Ns,Ns)); Abox= [Abox;-Abox];
% bsup = 0.75*abs(randn(Ns,1)); binf=-1*abs(randn(Ns,1)); % binf=-bsup; %
% bbox= [bsup;-binf];
%% 
%% Create larger set of parallel faces
% The box envelope is not correct
% alphaSpace gives a convex hull of points but constraints are not guaranteed inside   
% Nc=Ns + 1; % The number of constrains is 2*Nc, arbitrary but >= 2*Ns 
% Abox= abs(randn(Nc,Ns)); Abox= [Abox;-Abox];
% bsup = 1*abs(randn(Nc,1)); binf=-1*abs(randn(Nc,1)); %-bsup;
% bbox= [bsup;-binf];
%% Create general set of linear constraints
% The box envelope is not correct
% alphaSpace gives a convex hull of points but constraints are not guaranteed inside   
Nc=Ns+3; % The number of constrains is 2*Nc, arbitrary but >= 2*Ns 
Abox= [abs(randn(Nc,Ns));-abs(randn(Nc,Ns))];
bbox = [abs(randn(Nc,1)); abs(randn(Nc,1))];

%% This section is tantamount to: Plot_Boxes(Ns, Abox, bbox)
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

clf;
plot(alphaShape(Zb',Inf),'FaceColor','blue','EdgeColor','none','FaceAlpha',0.5) 
hold on;
%% Test a few points
for i=1:1000 %10^(Ns+1)
    x=randn(Ns,1); 
    if(isinBox(x,Abox,bbox))
        if Ns==2, plot(x(1,1),x(2,1),'g*'), elseif Ns==3, plot3(x(1),x(2),x(3),'g*'), end
    else
         if Ns==2, plot(x(1,1),x(2,1),'r*'), elseif Ns==3, plot3(x(1),x(2),x(3),'r*'), end
    end
end
