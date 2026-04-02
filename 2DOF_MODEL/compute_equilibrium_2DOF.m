function [q_eq] = compute_equilibrium_2DOF(C_i, L1, L2, L3)
%COMPUTE_EQUILIBRIUM_2DOF  Calcola il punto di equilibrio 2DOF del robot
%tensegrity risolvendo G(q) = 0 tramite fsolve.
%
% Il punto di equilibrio e' definito come il vettore q=[x1;x2] che azzera
% il gradiente dell'energia potenziale dei DE: G(q) = dV/dq = 0
%
% INPUT:
%   C_i : vettore [1x3] dei coefficienti del modello DE  (es. [3.8,0.42,-0.52]*1e5)
%   L1  : lunghezza naturale DE [m]                      (es. 23.5e-3)
%   L2  : lunghezza L2 DE [m]                            (es. 77.7e-3)
%   L3  : spessore DE [m]                                (es. 0.05e-3)
%
% OUTPUT:
%   q_eq : punto di equilibrio [x1_eq; x2_eq] in [m]

%Punto iniziale per fsolve
q0 = [0; -0.051];

%Opzioni fsolve
options = optimoptions('fsolve', ...
    'Display',       'iter', ...
    'TolFun',        1e-12, ...
    'TolX',          1e-12, ...
    'MaxIterations', 1000);

%Risoluzione
[q_eq, F, exitflag, output] = fsolve(@(q) G_eval(q, C_i, L1, L2, L3), q0, options);

%Diagnostica
if exitflag > 0
    fprintf('\n[OK] Equilibrio trovato:\n');
    fprintf('     x1_eq = %.6f m\n', q_eq(1));
    fprintf('     x2_eq = %.6f m\n', q_eq(2));
    fprintf('     |G(q_eq)| = %.2e\n', norm(F));
else
    warning('fsolve non ha convergito (exitflag=%d). Verificare q0 o i parametri.', exitflag);
    fprintf('Output fsolve:\n'); disp(output);
end

end


%% -----------------------------------------------------------------------
function G_num = G_eval(q_num, C_i, L1, L2, L3)
%G_EVAL  Valuta numericamente il gradiente dell'energia potenziale G(q)
%        per un dato vettore q=[x1;x2] (versione 2DOF, no simbolica).

x1_n = q_num(1);
x2_n = q_num(2);

%Calcolo punti cinematica 2DOF (funzione numerica)
[p, d, ~] = tensegrity_robot_kinematics_CAD_2DOF(x1_n, x2_n);

%Lunghezze DE
l_DE = spring_displacement_2DOF(p, d);  % [4x1]

%Numero attuatori
m = 4;

%Calcolo gradiente numerico di V_DE rispetto a q con differenze finite
eps_fd = 1e-7;
G_num  = zeros(2,1);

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
%V_DE_EVAL  Calcola l'energia potenziale V_DE per un dato q numerico.

[p, d, ~] = tensegrity_robot_kinematics_CAD_2DOF(q_num(1), q_num(2));
l_DE = spring_displacement_2DOF(p, d);

V = 0;
for i = 1:m
    s_i = ( l_DE(i)^2 ) / ( L1^2 ) + (2*L1 / l_DE(i)) - 3;  
    for j = 1:3
        if m==2 || m==3  
            V = V + 3*2 * L1 * L2 * L3 * C_i(:,j) * ( s_i ^ j );
        else
            V = V + 2 * L1 * L2 * L3 * C_i(:,j) * ( s_i ^ j );
        end
    end
end

end