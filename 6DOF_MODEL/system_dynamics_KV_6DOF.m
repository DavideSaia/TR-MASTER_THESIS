function q_pp = system_dynamics_KV_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_base)
% SYSTEM_DYNAMICS_KV_6DOF Dinamica del robot tensegrity a 6 DOF
% Attrito: RegCoulomb (con asimmetria fwd/bwd su x) + termine viscoso lineare (nuovo)
% + Kelvin-Voigt con SOLO d_KV_base (scalare).
%
% EQUAZIONE DEL MOTO:
%   M * q_pp = J_att*u - G + D_friction + D_KV
%
% INPUT:
%   q [6×1]         : [x1; y1; alpha1; x2; y2; alpha2]  (posizioni generalizzate)
%   q_p [6×1]       : derivate prime (velocità generalizzate)
%   u [4×1]         : forze nei Dielectric Elastomer actuators (DE)
%   Z1, Z2 [3×3]    : matrici di inerzia dei due corpi (usiamo solo Z(1,1) = massa)
%   J_att [6×4]     : Jacobiano di attuazione
%   G [6×1]         : gradiente dell'energia potenziale (forze conservative)
%   M [6×6]         : matrice di massa generalizzata
%
%   mu_params [11×1]: PARAMETRI ATTRITO (minimali, fisicamente coerenti)
%       1  mu_s_x_fwd      (longitudinale x, avanzamento - statico)
%       2  mu_c_x_fwd      (longitudinale x, avanzamento - cinematico)
%       3  mu_s_x_bwd      (longitudinale x, arretramento - statico)
%       4  mu_c_x_bwd      (longitudinale x, arretramento - cinematico)
%       5  mu_s_y          (laterale y - statico, condiviso)
%       6  mu_c_y          (laterale y - cinematico, condiviso)
%       7  mu_s_rot        (rotazionale yaw - statico, condiviso)
%       8  mu_c_rot        (rotazionale yaw - cinematico, condiviso)
%       9  alpha_fric      (scala transizione Stribeck v^2)
%      10  beta_fric       (ripidezza della tanh direzionale)
%      11  d_visc_base     ← NUOVO: coefficiente di attrito viscoso lineare (condiviso x e y)
%
%   d_KV_base [scalar] : coefficiente di smorzamento Kelvin-Voigt (solo sulle molle DE)
%
% OUTPUT:
%   q_pp [6×1] : accelerazioni generalizzate (seconda derivata di q)

% ====================== COSTANTI FISICHE ======================
g = 9.81;

% Forze normali (peso dei due corpi)
Fn_front = Z1(1,1) * g;
Fn_back  = Z2(1,1) * g;

% ====================== ESTRAZIONE PARAMETRI ======================
mu_s_x_fwd = mu_params(1);  mu_c_x_fwd = mu_params(2);
mu_s_x_bwd = mu_params(3);  mu_c_x_bwd = mu_params(4);
mu_s_y     = mu_params(5);  mu_c_y     = mu_params(6);
mu_s_rot   = mu_params(7);  mu_c_rot   = mu_params(8);
alpha_fric = max(mu_params(9),  eps);           % evita valori negativi o zero
beta_fric  = min(max(mu_params(10), eps), 200.0); % limita per stabilità numerica
d_visc     = max(mu_params(11), 0);             % coefficiente viscoso lineare [s^-1]

% ====================== STATI DEL SISTEMA ======================
alpha1 = q(3);   alpha2 = q(6);

% Velocità nel frame world
vx_f_w = q_p(1);  vy_f_w = q_p(2);  omega_f = q_p(3);
vx_b_w = q_p(4);  vy_b_w = q_p(5);  omega_b = q_p(6);

% Matrici di rotazione world → body
c1 = cos(alpha1);  s1 = sin(alpha1);
c2 = cos(alpha2);  s2 = sin(alpha2);

R_wb_f = [ c1,  s1; -s1,  c1];
R_wb_b = [ c2,  s2; -s2,  c2];

% Velocità trasformate nel frame body (per attrito)
v_f_body = R_wb_f * [vx_f_w; vy_f_w];
v_b_body = R_wb_b * [vx_b_w; vy_b_w];

vx_f = v_f_body(1);   vy_f = v_f_body(2);
vx_b = v_b_body(1);   vy_b = v_b_body(2);

% ====================== ATTRITO LONGITUDINALE X (asimmetrico fwd/bwd + viscoso) ======================
% Transizione Stribeck
trans_fx = 1 - tanh(alpha_fric * vx_f^2);
mu_fwd_f = mu_c_x_fwd + (mu_s_x_fwd - mu_c_x_fwd) * trans_fx;
mu_bwd_f = mu_c_x_bwd + (mu_s_x_bwd - mu_c_x_bwd) * trans_fx;

sx_f = tanh(beta_fric * vx_f);
gb_f = (1 - sx_f) / 2;
mu_x_f = mu_fwd_f + gb_f * (mu_bwd_f - mu_fwd_f);

% Forza Coulomb + termine viscoso lineare
Fx_f_body = -Fn_front * mu_x_f * sx_f  -  d_visc * Fn_front * vx_f;

% Corpo posteriore (stessa logica)
trans_bx = 1 - tanh(alpha_fric * vx_b^2);
mu_fwd_b = mu_c_x_fwd + (mu_s_x_fwd - mu_c_x_fwd) * trans_bx;
mu_bwd_b = mu_c_x_bwd + (mu_s_x_bwd - mu_c_x_bwd) * trans_bx;

sx_b = tanh(beta_fric * vx_b);
gb_b = (1 - sx_b) / 2;
mu_x_b = mu_fwd_b + gb_b * (mu_bwd_b - mu_fwd_b);

Fx_b_body = -Fn_back * mu_x_b * sx_b  -  d_visc * Fn_back * vx_b;

% ====================== ATTRITO LATERALE Y (simmetrico + viscoso) ======================
regCoulomb = @(v, mu_s, mu_c) ...
    -(mu_c + (mu_s - mu_c) .* (1 - tanh(alpha_fric .* v.^2))) .* tanh(beta_fric .* v);

Fy_f_body = regCoulomb(vy_f, mu_s_y, mu_c_y) * Fn_front  -  d_visc * Fn_front * vy_f;
Fy_b_body = regCoulomb(vy_b, mu_s_y, mu_c_y) * Fn_back   -  d_visc * Fn_back  * vy_b;

% ====================== ATTRITO ROTAZIONALE (yaw) - solo Coulomb ======================
T_f = regCoulomb(omega_f, mu_s_rot, mu_c_rot);
T_b = regCoulomb(omega_b, mu_s_rot, mu_c_rot);

% ====================== TRASFORMAZIONE FORZE DAL BODY AL WORLD FRAME ======================
R_bw_f = R_wb_f.';   % body → world
R_bw_b = R_wb_b.';

F_f_world = R_bw_f * [Fx_f_body; Fy_f_body];
F_b_world = R_bw_b * [Fx_b_body; Fy_b_body];

Fx_f = F_f_world(1);   Fy_f = F_f_world(2);
Fx_b = F_b_world(1);   Fy_b = F_b_world(2);

% Forze generalizzate di attrito
D_friction = [Fx_f; Fy_f; T_f; Fx_b; Fy_b; T_b];

% ====================== KELVIN-VOIGT (smorzamento visco-elastico nelle molle DE) ======================
l_DE_dot = J_att' * q_p;                    % velocità di allungamento delle 4 molle
D_KV     = -d_KV_base * (J_att * l_DE_dot); % forza di smorzamento proiettata

% ====================== FORZE TOTALI ATTIVE E ACCELERAZIONI ======================
active_forces = J_att * u - G + D_friction + D_KV;

% Risoluzione del sistema lineare per le accelerazioni
q_pp = M \ active_forces;

end