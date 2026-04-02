%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% FULL OPTIMIZATION SCRIPT USING PATTERNSEARCH (GLOBAL OPTIMIZER)
% - Runs on a parallel worker via parfeval (no focus stealing)
% - Optimization progress printed in Command Window via diary polling
% - Per-frequency velocity printed at each cost evaluation
% - Results saved to .mat/obtained_res.mat when finished
%
% To cancel at any time:     cancel(f_job); delete(f_job)
% To stop polling but keep
%   optimization running:    Ctrl+C  (worker keeps going)
% To load results manually:  load('.mat/obtained_res.mat')
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clear; clc; close all;

% Load params and data
addpath("fcn");
load("symbolic_fcn_final.mat", "J_f", "M_mat");
load("G_matrix.mat");
load("exp_res.mat");
syms x1 x2 real
g = 9.806;

% ===========================================================
% Select frequencies to analyze
% ===========================================================
f_ident = 2:length(f_gt);
f_use   = f_gt(f_ident);
v_use   = v_gt(f_ident);

% ===========================================================
% Parameter bounds
% toOpt = [mu_s_fwd, mu_c_fwd, alpha, d_KV, k_C1]
%
%   mu_s_fwd : static friction coefficient        [0.10 – 1.00]
%   mu_c_fwd : kinetic friction coefficient        [0.05 – 0.80]
%   alpha    : transition sharpness [1/(m/s)^2]   [200 – 20000]
%   d_KV     : Kelvin-Voigt damping coefficient   [0.005 – 0.150]
%   k_C1     : stiffness scaling factor            [1.00 – 1.70]
% ===========================================================
lb     = [0.10, 0.05,   200, 0.005, 1.00];
ub     = [1.00, 0.80, 20000, 0.150, 1.70];
toOpt0 = [0.60, 0.30,  2000, 0.030, 1.35];

% ===========================================================
% Optimization settings
% ===========================================================
max_evals = 1000;   % <-- set maximum number of cost evaluations here
max_iter  = 300;

% ===========================================================
% Output folder
% ===========================================================
if ~exist('.mat', 'dir')
    mkdir('.mat');
end

% ===========================================================
% Launch optimization on background worker
% ===========================================================
pool  = gcp();
f_job = parfeval(pool, @run_opt, 0, ...
    f_use, v_use, M_mat, J_f, G_f, x1, x2, lb, ub, toOpt0, max_evals, max_iter);

fprintf('\n=== Optimization started in background ===\n');
fprintf('Max evaluations: %d\n', max_evals);
fprintf('To cancel:       cancel(f_job); delete(f_job)\n');
fprintf('To stop polling: Ctrl+C  (worker keeps running)\n');
fprintf('Results will be saved to .mat/obtained_res.mat\n');
fprintf('==========================================\n\n');

% ===========================================================
% POLLING LOOP — prints worker diary incrementally every 5s
% Ctrl+C stops only the polling, worker continues unaffected
% ===========================================================
poll_interval = 5;
printed_chars = 0;

while ~strcmp(f_job.State, 'finished') && ~strcmp(f_job.State, 'failed')
    pause(poll_interval);

    diary_text = f_job.Diary;
    new_text   = diary_text(printed_chars+1:end);

    if ~isempty(new_text)
        fprintf('%s', new_text);
        printed_chars = length(diary_text);
    end
end

% Print any remaining output
diary_text = f_job.Diary;
new_text   = diary_text(printed_chars+1:end);
if ~isempty(new_text)
    fprintf('%s', new_text);
end

if strcmp(f_job.State, 'finished')
    fprintf('\n=== Optimization finished ===\n');
    fprintf('Load results: load(''.mat/obtained_res.mat'')\n\n');
else
    fprintf('\n=== Optimization FAILED — check f_job.Diary ===\n\n');
end

% ===========================================================
% OPTIONAL — manual plot after optimization finishes
% Run this block separately once f_job.State == 'finished'
% ===========================================================
%{
load('.mat/obtained_res.mat', 'toOpt_opt', 'fval_opt', 'v_opt', 'f_use', 'v_use');
figure;
plot(f_use, v_opt, "r--o", "LineWidth", 2, "MarkerFaceColor","r"); hold on;
plot(f_use, v_use, "bo-",  "LineWidth", 2, "MarkerFaceColor","b");
grid on;
xlabel("f (Hz)"); ylabel("velocity (mm/s)");
legend("optimized","experimental");
title("Final optimized model");
disp("Optimized parameters:"); disp(toOpt_opt);
disp("Final RMS error:");      disp(fval_opt);
%}

%% ===========================================================
% BACKGROUND OPTIMIZATION FUNCTION (runs on worker)
% ===========================================================
function run_opt(f_use, v_use, M_mat, J_f, G_f, x1, x2, lb, ub, toOpt0, max_evals, max_iter)

    wrapper = @(toOpt) rms_cost(toOpt, f_use, v_use, M_mat, J_f, G_f, x1, x2);

    opts = optimoptions('patternsearch', ...
        'Display','iter', ...
        'MaxFunctionEvaluations', max_evals, ...
        'MaxIterations',          max_iter, ...
        'MeshTolerance',          1e-5, ...
        'StepTolerance',          1e-5);

    [toOpt_opt, fval_opt] = patternsearch(wrapper, toOpt0, [],[],[],[], lb, ub, [], opts);

    v_opt = simulate_model(toOpt_opt, f_use, M_mat, J_f, G_f, x1, x2);

    save(fullfile('.mat', 'obtained_res.mat'), ...
        'toOpt_opt', 'fval_opt', 'v_opt', 'f_use', 'v_use');

    fprintf('\n=== FINAL RESULT ===\n');
    fprintf('  mu_s_fwd = %.4f\n', toOpt_opt(1));
    fprintf('  mu_c_fwd = %.4f\n', toOpt_opt(2));
    fprintf('  alpha    = %.1f\n',  toOpt_opt(3));
    fprintf('  d_KV     = %.5f\n', toOpt_opt(4));
    fprintf('  k_C1     = %.4f\n', toOpt_opt(5));
    fprintf('  RMS error = %.4f mm/s\n', fval_opt);
    fprintf('====================\n');
end

%% ===========================================================
% COST FUNCTION — prints parameters and per-frequency results
% ===========================================================
function cost = rms_cost(toOpt, f_gt, v_gt, M_mat, J_f, G_f, x1, x2)

    v_pred = simulate_model(toOpt, f_gt, M_mat, J_f, G_f, x1, x2);
    cost   = sqrt(mean((v_pred - v_gt).^2));

    fprintf('\n--- Evaluation ---\n');
    fprintf('  mu_s=%.3f  mu_c=%.3f  alpha=%.0f  dKV=%.4f  kC=%.3f\n', ...
        toOpt(1), toOpt(2), toOpt(3), toOpt(4), toOpt(5));
    fprintf('  %6s   %8s   %8s   %8s\n', 'f(Hz)', 'v_exp', 'v_sim', 'err');
    for k = 1:length(f_gt)
        fprintf('  %6.1f   %8.3f   %8.3f   %+8.3f\n', ...
            f_gt(k), v_gt(k), v_pred(k), v_pred(k)-v_gt(k));
    end
    fprintf('  RMS = %.4f mm/s\n', cost);
end

%% ===========================================================
% SIMULATION FUNCTION
% ===========================================================
function v_avg = simulate_model(toOpt, f_gt, M_mat, J_f, G_f, x1, x2)

    mu_s_fwd = toOpt(1);
    mu_c_fwd = toOpt(2);
    alpha    = toOpt(3);
    d_KV     = toOpt(4);
    k_C1     = toOpt(5);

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

        config = HybridSolverConfig('AbsTol',1e-4,'RelTol',1e-4);
        sol    = my_robot.solve(q0, tspan_h, jspan, config);

        my_ind   = find((sol.t >= 0.8 & sol.t < 1) == true);
        v_avg(k) = mean(sol.x(my_ind, 3))*1000;
    end
end