function q_pp = system_dynamics_KV_2DOF(q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_vec, omega)
%SYSTEM_DYNAMICS_REGCOULOMB_2DOF  Dinamica tensegrity robot 2DOF
%                                  RegCoulomb + KV frequenza-dipendente
%
% EQUAZIONE DEL MOTO:
%   M * q_pp = J_att*u - G + D_regcoulomb + D_KV
%
% D_regcoulomb [2x1] — Attrito Coulomb Regularizzato:
%   La transizione statico->cinetico usa vx^2 (non |vx|) per garantire
%   derivata nulla in vx=0 => nessuna stiffness numerica a qualsiasi frequenza.
%   trans(vx) = 1 - tanh(alpha * vx^2)
%   mu_eff(vx) = mu_c + (mu_s - mu_c) * trans(vx)
%   Blend forward/backward mantiene il ratchet effect:
%     vx>0: mu_eff_f (avanzamento, attrito basso)
%     vx<0: blend verso mu_eff_b (arretramento, attrito alto)
%   Fx = -F_n * mu_blend(vx) * tanh(beta * vx)
%
% D_KV [2x1] — Kelvin-Voigt frequenza-dipendente:
%   d_KV_eff = d_KV_base + d_KV2 * omega
%   D_KV = -d_KV_eff * J_att * J_att' * q_p
%   Fisicamente: i DE sono viscoelastici, lo smorzamento cresce con omega.
%   Questo allarga il picco di risonanza senza schiacciare i fianchi.
%
% -----------------------------------------------------------------------
% INPUT:
%   q_p       [2x1]  : velocita' generalizzate [x1p; x2p]
%   u         [4x1]  : forze di attuazione DE
%   Z1        [1x1 o 3x3]: blocco massa corpo anteriore (si usa Z1(1,1))
%   Z2        [1x1 o 3x3]: blocco massa corpo posteriore (si usa Z2(1,1))
%   J_att     [2x4]  : jacobiano di attuazione 2DOF
%   G         [2x1]  : gradiente energia potenziale
%   M         [2x2]  : matrice di massa 2DOF
%   mu_params [6x1]  : parametri attrito RegCoulomb
%                      [mu_s_f, mu_c_f, mu_s_b, mu_c_b, alpha, beta]
%     mu_s_f : coefficiente statico  corpo anteriore        [> mu_c_f]
%     mu_c_f : coefficiente cinetico corpo anteriore
%     mu_s_b : coefficiente statico  corpo posteriore       [> mu_c_b]
%     mu_c_b : coefficiente cinetico corpo posteriore
%     alpha  : scala transizione [1/(m/s)^2], range 200-5000
%              Equivalenza: alpha = 1/(2*v_sc^2), v_sc~10-70 mm/s
%     beta   : ripidezza tanh direzionale [s/m], clampato <= 200
%   d_KV_vec  [2x1]  : parametri smorzamento KV
%                      [d_KV_base, d_KV2]
%     d_KV_base : smorzamento KV costante   [N*s/m]   >= 0
%     d_KV2     : smorzamento KV per omega  [N*s^2/m] >= 0
%   omega     [scalar]: pulsazione di eccitazione corrente [rad/s]
%                       = 2*pi*f_eccitazione
%
% OUTPUT:
%   q_pp  [2x1]: accelerazioni generalizzate [x1pp; x2pp]
%
% -----------------------------------------------------------------------
% CONFIGURAZIONE BLOCCO MATLAB FUNCTION NEL SIMULINK:
%   Ingressi da aggiungere/modificare rispetto alle versioni precedenti:
%     mu_params [6x1] -> From Workspace (var: mu_params)   [invariato]
%     d_KV_vec  [2x1] -> From Workspace (var: d_KV_vec)    [era d_KV scalare]
%     omega     [1x1] -> From Workspace (var: omega)       [NUOVO ingresso separato]
%   Chiamata:
%     system_dynamics_RegCoulomb_2DOF(q_p,u,Z1,Z2,J_att,G,M,mu_params,d_KV_vec,omega)
%   Tutti e tre i valori vengono aggiornati nel workspace dall'ottimizzatore
%   prima di ogni sim() con assignin('base', ...).
% -----------------------------------------------------------------------

g = 9.81;

% ---- Masse e forze normali -------------------------------------------
M_front_block = Z1(1,1);
M_back_block  = Z2(1,1);
F_n_front     = M_front_block * g;
F_n_back      = M_back_block  * g;

% ---- Parametri RegCoulomb [6x1] -------------------------------------
mu_s_f = mu_params(1);
mu_c_f = mu_params(2);
mu_s_b = mu_params(3);
mu_c_b = mu_params(4);
alpha  = mu_params(5);
beta   = min(mu_params(6), 200.0);   % clamp: beta > 200 non ha effetto utile

% ---- Parametri KV frequenza-dipendente [2x1] ------------------------
d_KV_base = d_KV_vec(1);
d_KV2     = d_KV_vec(2);

% Smorzamento KV effettivo alla frequenza corrente
d_KV_eff = d_KV_base + d_KV2 * omega;   % [N*s/m]

% ---- Velocita' lungo x dei due corpi --------------------------------
vx_f = q_p(1);
vx_b = q_p(2);

% ---- Attrito RegCoulomb ---------------------------------------------
% Corpo anteriore
trans_f   = 1 - tanh(alpha * vx_f^2);
mu_eff_ff = mu_c_f + (mu_s_f - mu_c_f) * trans_f;   % forward
mu_eff_bf = mu_c_b + (mu_s_b - mu_c_b) * trans_f;   % backward
sx_f      = tanh(beta * vx_f);
gb_f      = (1 - sx_f) / 2;
mu_fx     = mu_eff_ff + gb_f * (mu_eff_bf - mu_eff_ff);
Fx_f      = -F_n_front * mu_fx * sx_f;

% Corpo posteriore
trans_b   = 1 - tanh(alpha * vx_b^2);
mu_eff_fb = mu_c_f + (mu_s_f - mu_c_f) * trans_b;   % forward
mu_eff_bb = mu_c_b + (mu_s_b - mu_c_b) * trans_b;   % backward
sx_b      = tanh(beta * vx_b);
gb_b      = (1 - sx_b) / 2;
mu_bx     = mu_eff_fb + gb_b * (mu_eff_bb - mu_eff_fb);
Fx_b      = -F_n_back * mu_bx * sx_b;

D_regcoulomb = [Fx_f; Fx_b];

% ---- KV frequenza-dipendente ----------------------------------------
l_DE_dot = J_att' * q_p;                       % [4x1] vel. deformazione DE
D_KV     = -d_KV_eff * (J_att * l_DE_dot);     % [2x1]

% ---- Equazioni del moto ---------------------------------------------
active_forces = J_att * u - G + D_regcoulomb + D_KV;
q_pp          = M \ active_forces;

end