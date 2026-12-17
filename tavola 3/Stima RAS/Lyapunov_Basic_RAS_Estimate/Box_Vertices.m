function Zb = Box_Vertices(Ns, Abox, bbox)
% Computes vertices of a 2D or 3D box 
% within linear constraints
% Ns: number of states
% Abox*x-bbox<0: Linear constraints: 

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
