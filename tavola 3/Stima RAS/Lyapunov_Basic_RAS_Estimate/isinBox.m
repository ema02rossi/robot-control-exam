function ok = isinBox(x, Abox,bbox)
% if n-dim point x has coordinates 
% within a box described by inequalities
% Abox*x < bbox
% returns 1, otherwise 0
if sum(Abox*x-bbox >= 0)==0
    ok=1; % is in
else
    ok=0; % is out
end
end