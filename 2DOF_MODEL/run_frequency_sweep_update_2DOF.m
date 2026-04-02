function run_frequency_sweep_update_2DOF(mu_params, d_KV_vec, C_i, q0, f_vec, Tsim, V_max, t_regime)
%RUN_FREQUENCY_SWEEP_UPDATE_2DOF  Simulates the 2DOF tensegrity robot over a range
% of frequencies and compares results with experimental data using NRMSE.
%
% -----------------------------------------------------------------------
% INPUTS:
%   mu_params [6x1] : Friction parameters [mu_s_f, mu_c_f, mu_s_b, mu_c_b, alpha, beta]
%   d_KV_vec  [2x1] : Kelvin-Voigt parameters [d_KV_base, d_KV2]
%   C_i       [1x3] : DE model coefficients
%   q0        [2x1] : Initial state [x1; x2]
%   f_vec     [1xNf]: Frequency vector [Hz]
%   Tsim      [s]   : Simulation duration
%   V_max     [V]   : Max voltage
%   t_regime  [s]   : Steady-state start time
% -----------------------------------------------------------------------

% Default values for optional arguments
if nargin < 5 || isempty(f_vec),    f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60]; end
if nargin < 6 || isempty(Tsim),     Tsim     = 10;   end
if nargin < 7 || isempty(V_max),    V_max    = 1.1;  end
if nargin < 8 || isempty(t_regime), t_regime = 2;    end

model = 'tensegrity_robot_shift_2DOF';
Nf    = numel(f_vec);

% Input validation
assert(numel(mu_params) == 6, 'mu_params must be a 6-element vector');
assert(numel(d_KV_vec)  == 2, 'd_KV_vec must be a 2-element vector');

fprintf('=== RUN FREQUENCY SWEEP 2DOF ===\n');
fprintf('Simulink Model : %s\n', model);
fprintf('mu_params = [%.4f, %.4f, %.4f, %.4f, %.1f, %.4f]\n', ...
        mu_params(1), mu_params(2), mu_params(3), mu_params(4), mu_params(5), mu_params(6));

% Load experimental data with robust error checking
figFile = '..\ground_truth_avg_speed\Plot(mean of everything).fig';
try
    figExp   = openfig(figFile, 'invisible');
    axExp    = gca;
    
    % Try to find Scatter objects first
    allData = findall(axExp, 'Type', 'scatter');
    if isempty(allData)
        % Fallback to Line objects if Scatter is not found
        allData = findall(axExp, 'Type', 'line');
    end
    
    if isempty(allData)
        error('Could not find any Scatter or Line data in the .fig file.');
    end
    
    % Get data from the first valid object found
    f_exp_raw = allData(1).XData(:);
    v_exp_raw = allData(1).YData(:);
    close(figExp);

    % Map experimental data to the simulation frequency vector
    v_exp_opt = zeros(Nf, 1);
    for i = 1:Nf
        [~, idx]     = min(abs(f_exp_raw - f_vec(i)));
        v_exp_opt(i) = v_exp_raw(idx);
    end
    
    fprintf('Experimental data loaded: %d points found.\n\n', length(f_exp_raw));
catch ME
    error('Error loading experimental data: %s', ME.message);
end

% Assign parameters to base workspace
assignin('base', 'mu_params', reshape(mu_params, 1, 6));
assignin('base', 'd_KV_vec',  reshape(d_KV_vec, 1, 2));
assignin('base', 'C',         reshape(C_i, 1, 3));
assignin('base', 'q0',        q0);
assignin('base', 'V_max',     V_max);

% Simulation loop
vSys_mean_reg = zeros(Nf, 1);
sim_times     = zeros(Nf, 1);

fprintf('%-6s  %-12s  %-12s  %-10s  %-8s\n', ...
        'f[Hz]', 'vSim[mm/s]', 'vExp[mm/s]', 'err[mm/s]', 'time[s]');
fprintf('%s\n', repmat('-', 1, 58));

for k = 1:Nf
    omega = 2 * pi * f_vec(k);
    assignin('base', 'omega', omega);
    assignin('base', 'tau',   1 / (2.5 * omega));

    tic_sim = tic;
    try
        simOut = sim(model);
        sim_times(k) = toc(tic_sim);
        
        t      = simOut.q.time(:);
        q_mat  = squeeze(simOut.q.signals.values);
        if size(q_mat,1) ~= 2, q_mat = q_mat'; end
        
        % Velocity of the first body (numerical derivative)
        dt    = mean(diff(t));
        vq1_x = [0; diff(q_mat(1,:)') / dt];
        
        % Mean velocity in steady-state (mm/s)
        vSys_mean_reg(k) = 1e3 * mean(vq1_x(t >= t_regime));
        
        err_k = abs(vSys_mean_reg(k) - v_exp_opt(k));
        fprintf('%-6.1f  %-12.2f  %-12.2f  %-10.2f  %-8.2f\n', ...
                f_vec(k), vSys_mean_reg(k), v_exp_opt(k), err_k, sim_times(k));
    catch
        vSys_mean_reg(k) = NaN;
        fprintf('%-6.1f  %-12s  %-12.2f  %-10s\n', f_vec(k), 'FAILED', v_exp_opt(k), '-');
    end
end

% --- FINAL STATISTICS (NRMSE vs Range) ---
% 1. Global Absolute RMSE
rmse_global = sqrt(mean((vSys_mean_reg - v_exp_opt).^2, 'omitnan'));

% 2. Normalized RMSE based on the Range of experimental data
v_range     = max(v_exp_opt) - min(v_exp_opt);
nrmse_range = (rmse_global / v_range) * 100;

fprintf('\n%s\n', repmat('-', 1, 58));
fprintf('Global Absolute RMSE:       %.3f mm/s\n', rmse_global);
fprintf('GLOBAL NRMSE (vs Range):    %.2f %%\n',    nrmse_range);
fprintf('Total Simulation Time:      %.2f s\n\n',  sum(sim_times));

% Figure: Experiments vs Simulation
figure('Color', 'w', 'Position', [200 100 1100 600]);
hold on; grid on; box on;

plot(f_vec, vSys_mean_reg, '--k', 'LineWidth', 1.5);
scatter(f_vec, vSys_mean_reg, 100, 'b', 'filled', 'o', 'MarkerEdgeColor', 'k');
scatter(f_exp_raw, v_exp_raw, 120, 'r', 'filled', 's', 'MarkerEdgeColor', 'k');

xlabel('Frequency [Hz]', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Average Speed [mm/s]', 'FontSize', 12, 'FontWeight', 'bold');

% Subtitle string for plot
mu_str  = sprintf('[%.2f, %.2f, %.2f, %.2f, %.0f, %.1f]', mu_params);
sub_str = sprintf('\\mu_{params} = %s | RMSE = %.2f mm/s | NRMSE_{range} = %.2f%%', ...
                  mu_str, rmse_global, nrmse_range);

title({'Experiments vs Simulation — 2DOF Analysis', sub_str}, 'FontSize', 12, 'FontWeight', 'bold');
legend({'Sim Trend', 'Sim 2DOF', 'Experiments'}, 'Location', 'best');
hold off;

end