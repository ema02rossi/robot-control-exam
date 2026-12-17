function X0=uniform_samples_in_box(Ns,Abox,bbox,Nsamples)
% Alessandro Palleschi
X0=zeros(Ns,Nsamples); 
bounds = Abox.*bbox;
bounds_state = [];
for i=1:Ns
    bounds_state = [bounds_state bounds(find(bounds(:,i)),i)];
end
for i=1:Nsamples
    for j=1:Ns
        x_0(j) = -bounds_state(1,j).' + (bounds_state(1,j).'-bounds_state(end,j).')*rand(1,1);
    end
        x_0(4:end) = 0; % Initial states of controller are set to zero
X0(:,i)=x_0;
end