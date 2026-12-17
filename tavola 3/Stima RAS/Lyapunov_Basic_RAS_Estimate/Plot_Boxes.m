function Zb = Plot_Boxes(Ns, Abox, bbox,color)
% Draws a 2D or 3D box within linear constraints
% Ns: number of states
% Abox*x-bbox<0: Linear constraints: 
% Old version with randomized points is in Plot_Boxes_Random_Points.m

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
if nargin < 4, color = 'blue'; end%
%Suppresses warnings from alphashape
warning('off','MATLAB:alphaShape:DupPointsBasicWarnId')
if Ns<= 3
    figure(1);
    plot(alphaShape(Zb',Inf),'FaceColor',color,'EdgeColor','none','FaceAlpha',0.5)
else
    figure(1);
    plot(alphaShape(Zb(1:3,:)',Inf),'FaceColor',color,'EdgeColor','none','FaceAlpha',0.5)
    title('First three dimensions - Inbox')
    figure(2);
    plot(alphaShape(Zb(size(Zb,1)-2:size(Zb,1),:)',Inf),'FaceColor',color,'EdgeColor','none','FaceAlpha',0.5)
    title('Last three dimensions - Inbox')
end
% hold on;
