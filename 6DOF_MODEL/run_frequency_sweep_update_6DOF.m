function run_frequency_sweep_update_6DOF(mu_params, d_KV_vec, C_i, q0, f_vec, Tsim, V_max, t_regime)
%RUN_FREQUENCY_SWEEP_UPDATE_6DOF  Simulates the 6DOF tensegrity robot over a range
% of frequencies and compares results with experimental data.
%
% Corrected version (matches optimize_tensegrity_KV_6DOF_multistage.m)
% Main change: average velocity is now computed from both bodies (x1 and x2)

% Default values for optional arguments
if nargin < 5 || isempty(f_vec),    f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60]; end
if nargin < 6 || isempty(Tsim),     Tsim     = 10;   end
if nargin < 7 || isempty(V_max),    V_max    = 1.1;  end
if nargin < 8 || isempty(t_regime), t_regime = 2;    end

model = 'tensegrity_robot_6DOF';
Nf    = numel(f_vec);

% Input validation
assert(numel(mu_params) == 11, 'mu_params for 6DOF must be an 11-element vector');
assert(numel(d_KV_vec)  == 2,  'd_KV_vec must be a 2-element vector');

fprintf('=== RUN FREQUENCY SWEEP 6DOF ===\n');
fprintf('Simulink Model : %s\n', model);
fprintf('Identification Params: alpha = %.1f, beta = %.2f, d_visc = %.5f\n', ...
        mu_params(9), mu_params(10), mu_params(11));

% Load experimental data
figFile = '..\ground_truth_avg_speed\Plot(mean of everything).fig';
try
    figExp   = openfig(figFile, 'invisible');
    axExp    = gca;
    
    % Search for Scatter objects, fallback to Line objects
    allData = findall(axExp, 'Type', 'scatter');
    if isempty(allData), allData = findall(axExp, 'Type', 'line'); end
    
    if isempty(allData)
        error('Could not find any Scatter or Line data in the .fig file.');
    end
    
    f_exp_raw = allData(1).XData(:);
    v_exp_raw = allData(1).YData(:);
    close(figExp);

    % Interpolate experimental data to match simulation frequencies
    v_exp_opt = interp1(f_exp_raw, v_exp_raw, f_vec(:), 'linear', 'extrap');
    
    fprintf('Experimental data loaded: %d points found.\n\n', length(f_exp_raw));
catch ME
    error('Error loading experimental data: %s', ME.message);
end

% =========================================================================
% PARAMETER ASSIGNMENT
% =========================================================================

% --- C matrix: ensure it is 6×3 ---
if isequal(size(C_i), [1 3])
    C_formatted = repmat(C_i, 6, 1);   % expand 1×3 to 6×3
elseif isequal(size(C_i), [6 3])
    C_formatted = C_i;                 % already correct
else
    error('C_i must be either a 1×3 or 6×3 matrix.');
end

% --- mu_params: must be a COLUMN vector (11×1) ---
mu_params_formatted = reshape(mu_params, 11, 1);

% --- d_KV_base: use only the first element (scalar) ---
d_KV_base_val = d_KV_vec(1);

% Assign variables to base workspace for Simulink
assignin('base', 'mu_params',  mu_params_formatted);
assignin('base', 'C',          C_formatted);
assignin('base', 'q0',         q0(:));
assignin('base', 'V_max',      V_max);
assignin('base', 'd_KV_base',  d_KV_base_val);

% Simulation loop across the frequency sweep
vSys_mean_reg = zeros(Nf, 1);
sim_times     = zeros(Nf, 1);

fprintf('%-6s  %-12s  %-12s  %-10s  %-8s\n', ...
        'f[Hz]', 'vSim[mm/s]', 'vExp[mm/s]', 'err[mm/s]', 'time[s]');
fprintf('%s\n', repmat('-', 1, 58));

for k = 1:Nf
    % Calculate excitation angular frequency
    omega = 2 * pi * f_vec(k);
    assignin('base', 'omega', omega);
    
    % Low-pass filter time constant for velocity estimation (2.5 × bandwidth)
    assignin('base', 'tau', 1 / (2.5 * omega));

    tic_sim = tic;
    try
        % Run Simulink simulation
        simOut = sim(model);
        sim_times(k) = toc(tic_sim);
        
        % Extract simulation data
        t     = simOut.q.time(:);
        q_raw = squeeze(simOut.q.signals.values);
        
        % Ensure correct orientation [6 x TimeSteps]
        if size(q_raw, 1) ~= 6
            q_raw = q_raw';
        end
        
        % === CORRECT VELOCITY CALCULATION: average of x1 and x2 ===
        % (this matches the logic used in the optimization script)
        x1 = q_raw(1,:)';   % x-position of first body
        x2 = q_raw(4,:)';   % x-position of second body
        
        dt = mean(diff(t));
        
        vx1 = [0; diff(x1) / dt];
        vx2 = [0; diff(x2) / dt];
        
        % Average velocity in steady-state regime
        idx_reg = (t >= t_regime);
        v_mean  = 0.5 * (vx1(idx_reg) + vx2(idx_reg));
        vSys_mean_reg(k) = 1e3 * mean(v_mean);
        
        err_k = vSys_mean_reg(k) - v_exp_opt(k);   % signed error
        
        fprintf('%-6.1f  %-12.2f  %-12.2f  %-10.2f  %-8.2f\n', ...
                f_vec(k), vSys_mean_reg(k), v_exp_opt(k), err_k, sim_times(k));
    catch ME
        vSys_mean_reg(k) = NaN;
        fprintf('%-6.1f  %-12s  %-12.2f  %-10s  %-8s  [%s]\n', ...
                f_vec(k), 'FAILED', v_exp_opt(k), '-', '-', ME.identifier);
    end
end

% --- FINAL PERFORMANCE METRICS ---
rmse_global = sqrt(mean((vSys_mean_reg - v_exp_opt).^2, 'omitnan'));
v_range     = max(v_exp_opt) - min(v_exp_opt);
nrmse_range = (rmse_global / v_range) * 100;

fprintf('\n%s\n', repmat('-', 1, 58));
fprintf('Global Absolute RMSE:       %.3f mm/s\n', rmse_global);
fprintf('GLOBAL NRMSE (vs Range):    %.2f %%\n',    nrmse_range);
fprintf('Total Simulation Time:      %.2f s\n\n',  sum(sim_times));

% --- VISUALIZATION ---
figure('Color', 'w', 'Position', [200 100 1100 600]);
hold on; grid on; box on;

plot(f_vec, vSys_mean_reg, '--k', 'LineWidth', 1.5, 'HandleVisibility', 'off');
scatter(f_vec, vSys_mean_reg, 100, 'b', 'filled', 'o', 'MarkerEdgeColor', 'k');
scatter(f_exp_raw, v_exp_raw, 120, 'r', 'filled', 's', 'MarkerEdgeColor', 'k');

xlabel('Frequency [Hz]', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Average Speed [mm/s]', 'FontSize', 12, 'FontWeight', 'bold');

sub_str = sprintf('6DOF Model | \\alpha = %.1f | \\beta = %.2f | d_visc = %.5f | RMSE = %.2f mm/s | NRMSE_{range} = %.2f%%', ...
                  mu_params(9), mu_params(10), mu_params(11), rmse_global, nrmse_range);

title({'Experiments vs Simulation — 6DOF Sweep Analysis', sub_str}, ...
      'FontSize', 12, 'FontWeight', 'bold');

legend({'Simulation 6DOF (KV)', 'Experiments'}, 'Location', 'best');
hold off;

end