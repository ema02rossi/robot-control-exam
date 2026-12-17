function Xb=Plot_Boxes_Random_Points(Ns, Abox, bbox)
% Draws a Box
% Ns: number of states
% Abox, bbox: Limits in principal coordinates Abox*x-bbox<0
% Does not work with general constraints!
X=[];Xb=[];
for i=1:1000 %10^(Ns+1)
    x=1e3*randn(Ns,1); %random directions, magnified 
    % (should work also with inner initial guesses, but does not)
    X=[X,x];
    % Find a point on the box border in the same direction
    % bd=bbox-[x;-x]; %abs value of distances in 1-norm
    bd=Abox*x-bbox; %abs value of distances in 1-norm
    vmax=find(bd>0);
    for k=1:length(vmax)
        imax=vmax(k); jmax=imax;
        if imax>Ns, imax=imax-Ns; end % bd has 2*Ns elements
        xb=x*bbox(jmax)/abs(x(imax));
        if Abox*xb-bbox<=1e-4
            Xb=[Xb,xb];
        else
            %disp(['this xb must be discarded: ', num2str(xb')])
        end
    end
end 
%% Draw all points on the box
if Ns==2
%    plot(X(1,:),X(2,:),'r.'); hold on % tentative points in red 
    plot(Xb(1,:),Xb(2,:),'b.'); hold on % box boundary in blue
elseif Ns==3
%    plot3(X(1,:),X(2,:),X(3,:),'r.'); hold on % tentative points in red 
    plot3(Xb(1,:),Xb(2,:),Xb(3,:),'b.'); hold on  % box boundary in blue
else
%    disp('Sorry, no plot in more than 3d')
    figure(1);
    plot3(Xb(1,:),Xb(2,:),Xb(3,:),'og'); hold on  % box boundary in black
    title('First three dimensions - Inbox')
    figure(2);
    plot3(Xb(4,:),Xb(5,:),Xb(6,:),'og'); hold on  % box boundary in black
    title('Last three dimensions - Inbox')
end
%% Draw the convex hull of points
%K = convhull(Xb','Simplify',true);
%if Ns==3
% trisurf(K,Xb(1,:),Xb(2,:),Xb(3,:),'FaceColor','cyan','EdgeColor','none','FaceAlpha',0.5)
%end
% vedi anche 
%plot(alphaShape(Xb')) 
% specifies points (x,y) or (x,y,z) in the columns of matrix P.
%% Use alphaShape: Draw a bounding volume that envelops a set of 2-D or 3-D points. 
% You can manipulate the alphaShape object to tighten or loosen the fit 
% around the points to create a nonconvex region. 
% You also can add or remove points or suppress holes or regions.

% plot(alphaShape(Xb',Inf),'FaceColor','blue','EdgeColor','none','FaceAlpha',0.5) 

% la generazione di punti sul box non funziona ancora bene:
% quando x e' interno, puo' generare punti dentro il box 
% E.g. con bbox [2 2 -1 -1]
% x=[0.099932 0.11758]' produce Xb=[1, 1.1766] 
% Se x è esterno, sembra funzionare anche se con distribuzione non uniforme
% ad es. nei range (1<x1<2,x2=-1) e (x1=-1, 1<x2<2)