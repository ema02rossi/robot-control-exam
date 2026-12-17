clear; clc;

% --- input
matFile = "C_matrix.mat";

% --- output directory: Desktop/controllo dei robot/tavola 3
if ispc
    homeDir = getenv("USERPROFILE");
else
    homeDir = getenv("HOME");
end

outDir  = fullfile(homeDir, "Desktop", "controllo dei robot", "tavola 3");
if ~exist(outDir, "dir")
    mkdir(outDir);
end

outFile = fullfile(outDir, "matriceC.m");   % file .m che ricostruisce C

% --- carica .mat (ritorna una struct)
S = load(matFile);

% --- scegli la variabile: preferisci "C" se c'è, altrimenti la prima
if isfield(S, "C")
    C = S.C;
else
    fn = fieldnames(S);
    C = S.(fn{1});
end

% --- dimensioni della matrice
[m,n] = size(C);
disp(m); disp(n);

% --- apri file di output
fid = fopen(outFile, 'w');
assert(fid > 0, "Impossibile aprire il file di output.");

% --- header (SCRIPT, non funzione)
fprintf(fid, '%% Auto-generated on %s\n', datestr(now));
fprintf(fid, 'syms q1 q2 q3 q4 q5 q6 dq1 dq2 dq3 dq4 dq5 dq6 real\n');
fprintf(fid, 'C = sym(zeros(%d,%d));\n', m, n);

% --- scrive gli elementi (versione: salta gli zeri per ridurre il file)
for i = 1:m
    for j = 1:n
        e = C(i,j);
        if isequal(e, sym(0))
            continue;
        end
        fprintf(fid, 'C(%d,%d) = %s;\n', i, j, char(e));
    end
end

fclose(fid);

fprintf('Creato: %s (matrice %dx%d)\n', outFile, m, n);
