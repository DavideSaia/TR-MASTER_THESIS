function C_opt = optimize_yeoh_params(L1, L2, L3, target_freq)
%OPTIMIZE_YEOH_PARAMS Ottimizza i parametri Yeoh (C1, C2, C3) per ottenere
%la seconda frequenza modale pari a target_freq (Hz) nel sistema tensegrity 2DOF.
%
% INPUT:
% L1 : lunghezza naturale DE [m]
% L2 : lunghezza L2 DE [m]
% L3 : spessore DE [m]
% target_freq : frequenza modale target per la seconda modo [Hz]
%
% OUTPUT:
% C_opt : vettore ottimizzato [C1, C2, C3]


% Valori iniziali per C (dal codice fornito)
C0 = [3.8, 0.42, -0.52] * 1e5;

% Matrice di massa (hardcodata dai valori nel codice principale)
M1 = 0.03997; % kg
M3 = 0.03;    % kg
M2 = 0.04486; % kg
M_front = M1 + M3;
M_mat = [M_front, 0; 0, M2];

% Funzione obiettivo: quadrato della differenza sulla seconda frequenza
objective = @(C) (compute_second_modal_freq(C, L1, L2, L3, M_mat) - target_freq)^2;

% Opzioni per fminsearch (usa optimset invece di optimoptions)
options = optimset('Display', 'iter', ...
    'TolFun', 1e-6, ...
    'TolX', 1e-6, ...
    'MaxIter', 1000);

% Ottimizzazione
C_opt = fminsearch(objective, C0, options);

% Stampa diagnostica
fprintf('\n[OK] Parametri Yeoh ottimizzati:\n');
fprintf(' C1 = %.2f\n', C_opt(1));
fprintf(' C2 = %.2f\n', C_opt(2));
fprintf(' C3 = %.2f\n', C_opt(3));
second_freq_opt = compute_second_modal_freq(C_opt, L1, L2, L3, M_mat);
fprintf(' Seconda frequenza modale ottenuta: %.2f Hz (target: %.2f Hz)\n', second_freq_opt, target_freq);

end

%% -----------------------------------------------------------------------
function second_freq = compute_second_modal_freq(C, L1, L2, L3, M_mat)
%COMPUTE_SECOND_MODAL_FREQ Calcola la seconda frequenza modale (Hz) data C.

% Calcola punto di equilibrio
q_eq = compute_equilibrium_2DOF(C, L1, L2, L3);

% Calcola matrice di rigidezza K numericamente
K = compute_K(q_eq, C, L1, L2, L3);

% Problema agli autovalori
[~, D] = eig(inv(M_mat) * K);
omega = sqrt(diag(D));
modalFrequencies = sort(real(omega)) / (2 * pi);

% Seconda frequenza (assumendo almeno due modi)
if length(modalFrequencies) >= 2
    second_freq = modalFrequencies(2);
else
    error('Meno di due frequenze modali calcolate.');
end

end

%% -----------------------------------------------------------------------
function K = compute_K(q_eq, C, L1, L2, L3)
%COMPUTE_K Calcola la matrice di rigidezza K = dG/dq numericamente con differenze finite.

eps_fd = 1e-7;
n = 2; % DOF
K = zeros(n, n);
G_eq = G_eval(q_eq, C, L1, L2, L3);

for i = 1:n % per ogni riga di K (dG_i / dq_j)
    for j = 1:n % per ogni colonna
        q_p = q_eq; q_p(j) = q_p(j) + eps_fd;
        q_m = q_eq; q_m(j) = q_m(j) - eps_fd;
        G_p = G_eval(q_p, C, L1, L2, L3);
        G_m = G_eval(q_m, C, L1, L2, L3);
        K(i, j) = (G_p(i) - G_m(i)) / (2 * eps_fd);
    end
end

end

%% -----------------------------------------------------------------------
function [q_eq] = compute_equilibrium_2DOF(C_i, L1, L2, L3)
%COMPUTE_EQUILIBRIUM_2DOF Calcola il punto di equilibrio 2DOF del robot
%tensegrity risolvendo G(q) = 0 tramite fsolve.
%
% Il punto di equilibrio e' definito come il vettore q=[x1;x2] che azzera
% il gradiente dell'energia potenziale dei DE: G(q) = dV/dq = 0
%
% INPUT:
% C_i : vettore [1x3] dei coefficienti del modello DE (es. [3.8,0.42,-0.52]*1e5)
% L1 : lunghezza naturale DE [m] (es. 23.5e-3)
% L2 : lunghezza L2 DE [m] (es. 77.7e-3)
% L3 : spessore DE [m] (es. 0.05e-3)
%
% OUTPUT:
% q_eq : punto di equilibrio [x1_eq; x2_eq] in [m]
%Punto iniziale per fsolve
q0 = [0; -0.051];
%Opzioni fsolve
options = optimoptions('fsolve', ...
'Display', 'iter', ...
'TolFun', 1e-12, ...
'TolX', 1e-12, ...
'MaxIterations', 1000);
%Risoluzione
[q_eq, F, exitflag, output] = fsolve(@(q) G_eval(q, C_i, L1, L2, L3), q0, options);
%Diagnostica
if exitflag > 0
    fprintf('\n[OK] Equilibrio trovato:\n');
    fprintf(' x1_eq = %.6f m\n', q_eq(1));
    fprintf(' x2_eq = %.6f m\n', q_eq(2));
    fprintf(' |G(q_eq)| = %.2e\n', norm(F));
else
    warning('fsolve non ha convergito (exitflag=%d). Verificare q0 o i parametri.', exitflag);
    fprintf('Output fsolve:\n'); disp(output);
end
end
%% -----------------------------------------------------------------------
function G_num = G_eval(q_num, C_i, L1, L2, L3)
%G_EVAL Valuta numericamente il gradiente dell'energia potenziale G(q)
% per un dato vettore q=[x1;x2] (versione 2DOF, no simbolica).
x1_n = q_num(1);
x2_n = q_num(2);
%Calcolo punti cinematica 2DOF (funzione numerica)
[p, d, ~] = tensegrity_robot_kinematics_CAD_2DOF(x1_n, x2_n);
%Lunghezze DE
l_DE = spring_displacement_2DOF(p, d); % [4x1]
%Numero attuatori
m = 4;
%Calcolo gradiente numerico di V_DE rispetto a q con differenze finite
eps_fd = 1e-7;
G_num = zeros(2,1);
for k = 1:2
    q_p = q_num; q_p(k) = q_p(k) + eps_fd;
    q_m = q_num; q_m(k) = q_m(k) - eps_fd;
    V_p = V_DE_eval(q_p, C_i, L1, L2, L3, m);
    V_m = V_DE_eval(q_m, C_i, L1, L2, L3, m);
    G_num(k) = (V_p - V_m) / (2*eps_fd);
end
end
%% -----------------------------------------------------------------------
function V = V_DE_eval(q_num, C_i, L1, L2, L3, m)
%V_DE_EVAL Calcola l'energia potenziale V_DE per un dato q numerico.
[p, d, ~] = tensegrity_robot_kinematics_CAD_2DOF(q_num(1), q_num(2));
l_DE = spring_displacement_2DOF(p, d);
V = 0;
for i = 1:m
    s_i = (l_DE(i)^2) / (L1^2) + (2*L1 / l_DE(i)) - 3;
for j = 1:3
        V = V + 2 * L1 * L2 * L3 * C_i(j) * (s_i^j);
end
end
end