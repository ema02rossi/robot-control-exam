% funzione che esegue la Lie bracket tra i due campi vettoriali f e g
% x è lo stato
function L = lieBracket(f, G, x)

    % Jf = jacobian(f, x);
    % JG = jacobian(G, x);
    % 
    % l = Jf*G - JG*f;

    if (size(G,2) == 1)
        Jf = jacobian(f, x);
        JG = jacobian(G, x);

        L = Jf*G - JG*f;
    else
        Jf = jacobian(f, x);
        JG = jacobian(G', x);

        L = f'*JG' + G*Jf;
    end
end