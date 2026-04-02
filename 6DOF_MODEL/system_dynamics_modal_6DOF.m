function q_pp = system_dynamics_modal_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_base)
% SYSTEM_DYNAMICS_MODAL_6DOF  Dynamics of the 6-DOF tensegrity robot
%
% Friction model:
%   - RegCoulomb (Regularized Coulomb) with:
%       * Longitudinal X : asymmetric fwd/bwd (original)
%       * Lateral Y      : asymmetric right/left  [NEW — same tanh-blend logic as X]
%       * Rotational yaw : asymmetric cw/ccw       [NEW — same tanh-blend logic as X]
%   - Linear viscous term on X and Y (original)
%   - Kelvin-Voigt damping on DE springs (original)
%
% EQUATION OF MOTION:
%   M * q_pp = J_att*u - G + D_friction + D_KV
%
% INPUT:
%   q          [6x1]  : [x1; y1; alpha1; x2; y2; alpha2]  generalised positions
%   q_p        [6x1]  : generalised velocities
%   u          [4x1]  : forces in the 4 Dielectric Elastomer actuators (DE)
%   Z1, Z2     [3x3]  : inertia matrices of the two bodies (only Z(1,1)=mass used)
%   J_att      [6x4]  : actuation Jacobian
%   G          [6x1]  : potential energy gradient (conservative forces)
%   M          [6x6]  : generalised mass matrix
%
%   mu_params  [15x1] : FRICTION PARAMETERS (extended — physically consistent)
%       ---- Longitudinal X (asymmetric fwd / bwd) --- [original] ----
%        1  mu_s_x_fwd      static,  forward  (+vx)
%        2  mu_c_x_fwd      kinetic, forward  (+vx)
%        3  mu_s_x_bwd      static,  backward (-vx)
%        4  mu_c_x_bwd      kinetic, backward (-vx)
%       ---- Lateral Y (asymmetric right / left) --- [NEW] -----------
%        5  mu_s_y_right    static,  right (+vy in body frame)
%        6  mu_c_y_right    kinetic, right (+vy in body frame)
%        7  mu_s_y_left     static,  left  (-vy in body frame)
%        8  mu_c_y_left     kinetic, left  (-vy in body frame)
%       ---- Rotational yaw (asymmetric cw / ccw) --- [NEW] ----------
%        9  mu_s_rot_cw     static,  clockwise        (+omega)
%       10  mu_c_rot_cw     kinetic, clockwise        (+omega)
%       11  mu_s_rot_ccw    static,  counter-clockwise (-omega)
%       12  mu_c_rot_ccw    kinetic, counter-clockwise (-omega)
%       ---- Transition / viscous parameters --- [original, renumbered] ---
%       13  alpha_fric      Stribeck transition scale (v^2)
%       14  beta_fric       directional tanh steepness
%       15  d_visc_base     linear viscous coefficient (shared x and y)
%
%   d_KV_base  [scalar] : Kelvin-Voigt damping coefficient (DE springs only)
%
% OUTPUT:
%   q_pp [6x1] : generalised accelerations (second derivative of q)

% ====================== PHYSICAL CONSTANTS ======================
g = 9.81;

% Normal forces (weight of the two bodies)
Fn_front = Z1(1,1) * g;
Fn_back  = Z2(1,1) * g;

% ====================== PARAMETER EXTRACTION ======================

% --- X longitudinal (original) ---
mu_s_x_fwd = mu_params(1);   mu_c_x_fwd = mu_params(2);
mu_s_x_bwd = mu_params(3);   mu_c_x_bwd = mu_params(4);

% --- Y lateral (new: right = +vy, left = -vy) ---
mu_s_y_right = mu_params(5);  mu_c_y_right = mu_params(6);
mu_s_y_left  = mu_params(7);  mu_c_y_left  = mu_params(8);

% --- Rotational yaw (new: cw = +omega, ccw = -omega) ---
mu_s_rot_cw  = mu_params(9);  mu_c_rot_cw  = mu_params(10);
mu_s_rot_ccw = mu_params(11); mu_c_rot_ccw = mu_params(12);

% --- Transition / viscous (original, renumbered) ---
alpha_fric = max(mu_params(13), eps);              % avoid zero/negative
beta_fric  = min(max(mu_params(14), eps), 200.0);  % clamp for numerical stability
d_visc     = max(mu_params(15), 0);                % linear viscous coefficient [s^-1]

% ====================== SYSTEM STATES ======================
alpha1 = q(3);   alpha2 = q(6);

% Velocities in the world frame
vx_f_w = q_p(1);  vy_f_w = q_p(2);  omega_f = q_p(3);
vx_b_w = q_p(4);  vy_b_w = q_p(5);  omega_b = q_p(6);

% Rotation matrices world -> body
c1 = cos(alpha1);  s1 = sin(alpha1);
c2 = cos(alpha2);  s2 = sin(alpha2);

R_wb_f = [ c1,  s1; -s1,  c1];
R_wb_b = [ c2,  s2; -s2,  c2];

% Velocities in the body frame (for friction computation)
v_f_body = R_wb_f * [vx_f_w; vy_f_w];
v_b_body = R_wb_b * [vx_b_w; vy_b_w];

vx_f = v_f_body(1);   vy_f = v_f_body(2);
vx_b = v_b_body(1);   vy_b = v_b_body(2);

% ====================== LONGITUDINAL X FRICTION (asymmetric fwd/bwd + viscous) ======================
% Stribeck transition: blends between static and kinetic mu as speed increases
trans_fx = 1 - tanh(alpha_fric * vx_f^2);
mu_fwd_f = mu_c_x_fwd + (mu_s_x_fwd - mu_c_x_fwd) * trans_fx;
mu_bwd_f = mu_c_x_bwd + (mu_s_x_bwd - mu_c_x_bwd) * trans_fx;

% Directional blend: tanh(beta*vx) is +1 for fwd, -1 for bwd
% gb_f smoothly selects the bwd branch when vx < 0
sx_f = tanh(beta_fric * vx_f);
gb_f = (1 - sx_f) / 2;
mu_x_f = mu_fwd_f + gb_f * (mu_bwd_f - mu_fwd_f);

% Coulomb force + linear viscous term
Fx_f_body = -Fn_front * mu_x_f * sx_f  -  d_visc * Fn_front * vx_f;

% Rear body (same logic)
trans_bx = 1 - tanh(alpha_fric * vx_b^2);
mu_fwd_b = mu_c_x_fwd + (mu_s_x_fwd - mu_c_x_fwd) * trans_bx;
mu_bwd_b = mu_c_x_bwd + (mu_s_x_bwd - mu_c_x_bwd) * trans_bx;

sx_b = tanh(beta_fric * vx_b);
gb_b = (1 - sx_b) / 2;
mu_x_b = mu_fwd_b + gb_b * (mu_bwd_b - mu_fwd_b);

Fx_b_body = -Fn_back * mu_x_b * sx_b  -  d_visc * Fn_back * vx_b;

% ====================== LATERAL Y FRICTION (asymmetric right/left + viscous) [NEW] ======================
% Same tanh-blend logic as X, but now "right" (+vy) and "left" (-vy) can have
% different static and kinetic coefficients.
%
% Stribeck transition for Y
trans_fy = 1 - tanh(alpha_fric * vy_f^2);
mu_right_f = mu_c_y_right + (mu_s_y_right - mu_c_y_right) * trans_fy;
mu_left_f  = mu_c_y_left  + (mu_s_y_left  - mu_c_y_left)  * trans_fy;

% Directional blend: sy_f > 0 for right (+vy), sy_f < 0 for left (-vy)
% gb_fy selects the left branch when vy < 0
sy_f  = tanh(beta_fric * vy_f);
gb_fy = (1 - sy_f) / 2;
mu_y_f = mu_right_f + gb_fy * (mu_left_f - mu_right_f);

% Coulomb + viscous
Fy_f_body = -Fn_front * mu_y_f * sy_f  -  d_visc * Fn_front * vy_f;

% Rear body (same logic)
trans_by = 1 - tanh(alpha_fric * vy_b^2);
mu_right_b = mu_c_y_right + (mu_s_y_right - mu_c_y_right) * trans_by;
mu_left_b  = mu_c_y_left  + (mu_s_y_left  - mu_c_y_left)  * trans_by;

sy_b  = tanh(beta_fric * vy_b);
gb_by = (1 - sy_b) / 2;
mu_y_b = mu_right_b + gb_by * (mu_left_b - mu_right_b);

Fy_b_body = -Fn_back * mu_y_b * sy_b  -  d_visc * Fn_back * vy_b;

% ====================== ROTATIONAL YAW FRICTION (asymmetric cw/ccw) [NEW] ======================
% Same tanh-blend logic: "cw" = clockwise = positive omega,
%                        "ccw" = counter-clockwise = negative omega.
%
% Front body yaw
trans_fr = 1 - tanh(alpha_fric * omega_f^2);
mu_cw_f  = mu_c_rot_cw  + (mu_s_rot_cw  - mu_c_rot_cw)  * trans_fr;
mu_ccw_f = mu_c_rot_ccw + (mu_s_rot_ccw - mu_c_rot_ccw) * trans_fr;

sr_f  = tanh(beta_fric * omega_f);
gb_rf = (1 - sr_f) / 2;
mu_r_f = mu_cw_f + gb_rf * (mu_ccw_f - mu_cw_f);

T_f = -mu_r_f * sr_f;   % normalised torque (Fn already absorbed in mu definition)

% Rear body yaw
trans_br = 1 - tanh(alpha_fric * omega_b^2);
mu_cw_b  = mu_c_rot_cw  + (mu_s_rot_cw  - mu_c_rot_cw)  * trans_br;
mu_ccw_b = mu_c_rot_ccw + (mu_s_rot_ccw - mu_c_rot_ccw) * trans_br;

sr_b  = tanh(beta_fric * omega_b);
gb_rb = (1 - sr_b) / 2;
mu_r_b = mu_cw_b + gb_rb * (mu_ccw_b - mu_cw_b);

T_b = -mu_r_b * sr_b;   % normalised torque

% ====================== FORCE TRANSFORMATION: BODY -> WORLD FRAME ======================
R_bw_f = R_wb_f.';   % body -> world (transpose of world->body)
R_bw_b = R_wb_b.';

F_f_world = R_bw_f * [Fx_f_body; Fy_f_body];
F_b_world = R_bw_b * [Fx_b_body; Fy_b_body];

Fx_f = F_f_world(1);   Fy_f = F_f_world(2);
Fx_b = F_b_world(1);   Fy_b = F_b_world(2);

% Generalised friction forces [6x1]
D_friction = [Fx_f; Fy_f; T_f; Fx_b; Fy_b; T_b];

% ====================== KELVIN-VOIGT (visco-elastic damping in DE springs) ======================
% [ORIGINAL — unchanged]
l_DE_dot = J_att' * q_p;                    % elongation rate of the 4 DE springs
D_KV     = -d_KV_base * (J_att * l_DE_dot); % damping force projected back to generalised coords

% ====================== TOTAL ACTIVE FORCES AND ACCELERATIONS ======================
active_forces = J_att * u - G + D_friction + D_KV;

% Solve the linear system for generalised accelerations
q_pp = M \ active_forces;

end