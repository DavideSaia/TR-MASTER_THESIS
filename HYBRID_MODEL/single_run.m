clear; clc; close all;

% Load params and data
addpath("fcn");
load("symbolic_fcn_final.mat", "J_f", "M_mat");
load("G_matrix.mat");
load("exp_res.mat");
syms x1 x2 real
g = 9.806;

% ===========================================================
% Best parameters from optimization log
% toOpt = [mu_s_fwd, mu_c_fwd, alpha, d_KV, k_C1]
%   RMS = 11.7811 mm/s  (iter 30, eval 117)
% ===========================================================
opt_coeff = [0.225, 0.800, 9936, 0.0300, 1.225];

f_use = f_gt;
v_use = v_gt;

v_opt = simulate_model(opt_coeff, f_use, M_mat, J_f, G_f, x1, x2);

% ===========================================================
% Metrics
% ===========================================================
rmse  = sqrt(mean((v_use - v_opt).^2));
nrmse = rmse / (max(v_use) - min(v_use)) * 100;   % % of range

% ===========================================================
% Plot
% ===========================================================
figure;

% Simulation trend line (dashed, no markers) — background layer
plot(f_use, v_opt, "k--", "LineWidth", 1.5); hold on;

% Simulation 2DOF markers (blue circles, filled)
plot(f_use, v_opt, "o", ...
    "LineWidth",       1.5, ...
    "MarkerSize",      8,   ...
    "MarkerFaceColor", [0.00, 0.45, 0.74], ...
    "MarkerEdgeColor", [0.00, 0.45, 0.74], ...
    "Color",           [0.00, 0.45, 0.74]);

% Experimental data (red squares, filled)
plot(f_use, v_use, "s", ...
    "LineWidth",       1.5, ...
    "MarkerSize",      8,   ...
    "MarkerFaceColor", [0.85, 0.10, 0.10], ...
    "MarkerEdgeColor", [0.85, 0.10, 0.10], ...
    "Color",           [0.85, 0.10, 0.10]);

grid on;
xlabel("Frequency [Hz]",        "FontSize", 13);
ylabel("Average Speed [mm/s]",  "FontSize", 13);
legend("Simulation Trend", "Hybrid simulation 2DOF", "Experiments", ...
       "Location", "best", "FontSize", 11);
title(sprintf("Experiments vs Hybrid simulation | RMSE = %.4f mm/s | NRMSE = %.2f%%", ...
    rmse, nrmse), "FontSize", 12);

set(gca, "FontSize", 12, "Box", "on");

%% ===========================================================
% SIMULATION FUNCTION — uses new tensegrityRobot_twoMode
% with RegCoulomb stick/slip + KV damping
% ===========================================================
function v_avg = simulate_model(toOpt, f_gt, M_mat, J_f, G_f, x1, x2)

    mu_s_fwd = toOpt(1);   % static friction coefficient
    mu_c_fwd = toOpt(2);   % kinetic friction coefficient
    alpha    = toOpt(3);   % transition sharpness [1/(m/s)^2]
    d_KV     = toOpt(4);   % Kelvin-Voigt damping coefficient
    k_C1     = toOpt(5);   % stiffness scaling factor

    C   = [k_C1*3.6174, 0.4328, -0.5692]*1e5;
    Gg  = G_f(x1, x2, C);
    G_f = matlabFunction(Gg, 'Vars', [x1, x2]);

    v_avg = zeros(length(f_gt),1);

    for k = 1:length(f_gt)

        f = f_gt(k);

        beta_de = 2.47e-08;
        u_max   = beta_de * (3e+3)^2;
        t_end   = 1;

        [t_var, u] = input_sig(f, u_max, t_end);
        F   = griddedInterpolant(t_var, u, 'previous', 'nearest');
        u_t = @(t) F(t)';

        my_robot     = tensegrityRobot_twoMode();
        my_robot.M   = M_mat;
        my_robot.J   = J_f;
        my_robot.G   = G_f;
        my_robot.u_t = u_t;
        my_robot.Fc  = [mu_s_fwd; mu_c_fwd; alpha];
        my_robot.D   = d_KV;
        my_robot     = my_robot.init();

        q0      = [0; -0.0478; 0; 0; 1; 0];
        tspan_h = [0, t_end];
        jspan   = [0, inf];

        config = HybridSolverConfig('AbsTol',1e-5,'RelTol',1e-5);
        sol    = my_robot.solve(q0, tspan_h, jspan, config);

        my_ind   = find((sol.t >= 0.8 & sol.t < 1) == true);
        v_avg(k) = mean(sol.x(my_ind, 3))*1000;
    end
end
