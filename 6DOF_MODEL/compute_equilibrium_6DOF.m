function [q_eq, exitflag, output] = compute_equilibrium_6DOF(C_i, L1, L2, L3, q0)
%COMPUTE_EQUILIBRIUM_6DOF  Calcola il punto di equilibrio 6DOF del robot
%tensegrity risolvendo G(q) = 0 tramite fsolve.
%
% INPUT:
%   C_i : vettore [1x3] dei coefficienti del modello DE (es. [3.6174,0.4328,-0.5692]*1e5)
%   L1  : lunghezza naturale DE [m]                      (es. 23.5e-3)
%   L2  : lunghezza L2 DE [m]                            (es. 77.7e-3)
%   L3  : spessore DE [m]                                (es. 0.05e-3)
%   q0  : vettore iniziale [6x1] per fsolve
%
% OUTPUT:
%   q_eq      : punto di equilibrio [x1_eq; y1_eq; alpha1_eq; x2_eq; y2_eq; alpha2_eq]
%   exitflag  : flag di uscita di fsolve
%   output    : struttura di output di fsolve

%% Opzioni di fsolve
options = optimoptions('fsolve', ...
    'Display',       'iter', ...      % mostra iterazioni
    'TolFun',        1e-12, ...       % tolleranza sul residuo
    'TolX',          1e-12, ...       % tolleranza sulla variazione di q
    'MaxIterations', 1000, ...        % massimo numero di iterazioni
    'MaxFunctionEvaluations', 5000);  % massimo numero di valutazioni

%% Risoluzione del sistema non lineare
[q_eq, F, exitflag, output] = fsolve(@(q) G_eval_6DOF(q, C_i, L1, L2, L3), q0, options);

%% Diagnostica
if exitflag > 0
    fprintf('\n[OK] Equilibrio trovato:\n');
    fprintf('     x1_eq     = %.6f m\n', q_eq(1));
    fprintf('     y1_eq     = %.6f m\n', q_eq(2));
    fprintf('     alpha1_eq = %.6f rad\n', q_eq(3));
    fprintf('     x2_eq     = %.6f m\n', q_eq(4));
    fprintf('     y2_eq     = %.6f m\n', q_eq(5));
    fprintf('     alpha2_eq = %.6f rad\n', q_eq(6));
    fprintf('     |G(q_eq)| = %.2e\n', norm(F));
else
    warning('fsolve non ha convergito (exitflag=%d). Verificare q0 o i parametri.', exitflag);
    fprintf('Output fsolve:\n'); disp(output);
end

end

%% -----------------------------------------------------------------------
function G_val = G_eval_6DOF(q_num, C_i, L1, L2, L3)
%G_EVAL_6DOF  Valuta numericamente il gradiente dell'energia potenziale G(q)
%             per un dato vettore q = [x1; y1; alpha1; x2; y2; alpha2].
%             Usa differenze finite centrali.

eps_fd = 1e-7;      % passo per differenze finite
n = 6;              % numero di DOF
G_val = zeros(n, 1);

for k = 1:n
    q_p = q_num; q_p(k) = q_p(k) + eps_fd;
    q_m = q_num; q_m(k) = q_m(k) - eps_fd;
    
    V_p = V_DE_eval_6DOF(q_p, C_i, L1, L2, L3);
    V_m = V_DE_eval_6DOF(q_m, C_i, L1, L2, L3);
    
    G_val(k) = (V_p - V_m) / (2 * eps_fd);
end

end

%% -----------------------------------------------------------------------
function V = V_DE_eval_6DOF(q_num, C_i, L1, L2, L3)
%V_DE_EVAL_6DOF  Calcola l'energia potenziale V_DE per un dato q numerico.
%
%   q_num : [x1; y1; alpha1; x2; y2; alpha2]
%   C_i   : vettore [1x3] dei coefficienti DE
%   L1, L2, L3 : lunghezze caratteristiche DE
%
%   Restituisce V (scalare)

% Numero di attuatori
m = 4;

% Replicare i coefficienti per ogni DE (4 DE, ciascuno con 3 coefficienti)
C = repmat(C_i, m, 1);   % matrice 4x3

% Calcolo cinematico
[p, d, ~] = tensegrity_robot_kinematics_CAD(q_num(1), q_num(2), q_num(3), ...
                                              q_num(4), q_num(5), q_num(6));

% Lunghezze attuali dei DE
l_DE = spring_displacement(p, d);   % vettore [4x1]

% Energia potenziale totale
V= 0;
for i = 1:m
    s_i = ( l_DE(i)^2 ) / ( L1^2 ) + (2*L1 / l_DE(i)) - 3;  
    for j = 1:3
        if m==2 || m==3  
            V = V + 3*2 * L1 * L2 * L3 * C(i,j) * ( s_i ^ j );
        else
            V = V + 2 * L1 * L2 * L3 * C(i,j) * ( s_i ^ j );
        end
    end
end

end