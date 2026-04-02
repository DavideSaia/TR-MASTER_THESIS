function optimize_tensegrity_KV_2DOF_multistage_update()
%% ============================================================
% OTTIMIZZAZIONE MULTISTAGE 2DOF + RC + KV(ω) + C1_scale
% VERSIONE LOCALE - esplorazione ristretta intorno ai parametri buoni
% d_KV2 fisso a 0 - Stage 3 ottimizza solo C1_scale (max 40 eval)
% ============================================================

clc; close all;
clear functions;

fprintf('==========================================================\n');
fprintf('OTTIMIZZAZIONE MULTISTAGE - VERSIONE LOCALE\n');
fprintf('Esplorazione ristretta intorno ai parametri ottimi trovati\n');
fprintf('d_KV2 fisso = 0 | Stage 3 max 40 eval\n');
fprintf('==========================================================\n\n');

% ====================== OPZIONI DI RIPRESA ======================
START_FROM_STAGE   = 1;           
RESUME_CHECKPOINT  = true;        

checkpoint_dir = '.mat';
if ~exist(checkpoint_dir,'dir'), mkdir(checkpoint_dir); end
checkpoint_files = {
    fullfile(checkpoint_dir,'chkp_stage1.mat')
    fullfile(checkpoint_dir,'chkp_stage2.mat')
    fullfile(checkpoint_dir,'chkp_stage3.mat')
};

% ============================================================
% PARAMETRI OTTIMI ATTUALI (base per intervalli locali)
% ============================================================
mu_best     = [2.0129, 0.7565, 6.1577, 1.4610];
alpha_best  = 5258.2;
beta_best   = 21.3658;
dkvb_best   = 0.02157;
C1_best     = 1.0000;

fprintf('Parametri di riferimento per ottimizzazione locale:\n');
fprintf('  mu = [%.4f, %.4f, %.4f, %.4f]\n', mu_best);
fprintf('  alpha=%.1f  beta=%.4f  d_KV_base=%.5f  C1_scale=%.4f\n\n', ...
        alpha_best, beta_best, dkvb_best, C1_best);

% ============================================================
% CARICAMENTO VARIABILI BASE DAL WORKSPACE
% ============================================================
fprintf('Caricamento variabili dal workspace...\n');
required_vars = {'V_max', 'C', 'q0'};
missing_vars  = {};
for i = 1:length(required_vars)
    if ~evalin('base', sprintf('exist(''%s'', ''var'')', required_vars{i}))
        missing_vars{end+1} = required_vars{i};
    end
end
if ~isempty(missing_vars)
    error('Variabili mancanti nel workspace: %s\n', strjoin(missing_vars, ', '));
end

V_max = evalin('base', 'V_max');
C     = evalin('base', 'C');
q0    = evalin('base', 'q0');
fprintf('Variabili modello caricate correttamente\n');
C_originale = C;

% ============================================================
% CONFIGURAZIONE MODELLO SIMULINK
% ============================================================
model = 'tensegrity_robot_shift_2DOF';
if ~bdIsLoaded(model)
    load_system(model);
end

Tsim     = 10;
t_regime = 2;

set_param(model, 'StopTime', num2str(Tsim), 'Solver', 'ode15s', ...
    'RelTol', '1e-2', 'AbsTol', '1e-3', 'MaxStep', '0.001', ...
    'FastRestart', 'on');

% ============================================================
% FREQUENZE E PESI (leggermente rivisti per enfasi sul picco)
% ============================================================
f_opt  = [20,  35, 37.5,  40,  45,  50];
w_freq = [1.8, 1.2, 2.5,  2.0, 2.2, 1.8];   % peso aumentato su 37.5 Hz

f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60];
Nf_sweep = numel(f_vec);

% ============================================================
% CARICAMENTO DATI SPERIMENTALI
% ============================================================
figFile = '..\ground_truth_avg_speed\Plot(mean of everything).fig';
figExp  = openfig(figFile, 'invisible');
axExp   = gca;
allScatter = findall(axExp, 'Type', 'scatter');
if ~isempty(allScatter)
    f_exp = allScatter(1).XData(:);
    v_exp = allScatter(1).YData(:);
else
    allLines = findall(axExp, 'Type', 'line');
    f_exp = allLines(1).XData(:);
    v_exp = allLines(1).YData(:);
end
close(figExp);

Nf_opt    = numel(f_opt);
v_exp_opt = zeros(Nf_opt, 1);
for i = 1:Nf_opt
    [~, idx] = min(abs(f_exp - f_opt(i)));
    v_exp_opt(i) = v_exp(idx);
end

% ============================================================
% SETTINGS PROTEZIONI
% ============================================================
maxSimTime         = 45;
pause_between_sims = 0.4;
maxBatchTime       = 300;
max_consecutive_fails = 8;
tStart             = tic;

% ============================================================
% STAGE 1 – Attriti RC (intervalli locali)
% ============================================================
if START_FROM_STAGE <= 1 || ~RESUME_CHECKPOINT || ~exist(checkpoint_files{1}, 'file')
    fprintf('=== STAGE 1 === Ottimizzazione attriti RC (locale) ===\n');

    vars_stage1 = [
        optimizableVariable('mu_s_f', [1.6, 2.6], 'Transform', 'none')
        optimizableVariable('mu_c_f', [0.55, 0.95], 'Transform', 'none')
        optimizableVariable('mu_s_b', [5.0, 7.2], 'Transform', 'none')
        optimizableVariable('mu_c_b', [1.1, 1.8], 'Transform', 'none')
    ];

    initial_stage1 = [
        2.0129, 0.7565, 6.1577, 1.4610
        2.1000, 0.7800, 6.0000, 1.5000
        1.9000, 0.7200, 6.3000, 1.4000
    ];

    costFun_s1 = @(x) cost_local(x, model, C_originale, f_opt, v_exp_opt, ...
                       w_freq, t_regime, maxSimTime, pause_between_sims, ...
                       maxBatchTime, max_consecutive_fails, tStart, 'stage', 1);

    results_s1 = bayesopt(costFun_s1, vars_stage1, ...
        'MaxObjectiveEvaluations', 45, ...
        'UseParallel', false, ...
        'IsObjectiveDeterministic', true, ...
        'AcquisitionFunctionName', 'expected-improvement-per-second-plus', ...
        'ExplorationRatio', 0.4, ...          % più locale
        'InitialX', array2table(initial_stage1, 'VariableNames',{'mu_s_f','mu_c_f','mu_s_b','mu_c_b'}), ...
        'Verbose', 1);

    theta_s1 = table2array(results_s1.XAtMinObjective);
    save(checkpoint_files{1}, 'theta_s1', 'results_s1');
else
    load(checkpoint_files{1}, 'theta_s1');
    fprintf('Stage 1 caricato da checkpoint\n');
end

fprintf('\nStage 1 - Migliori attriti:\n');
fprintf('  mu_s_f=%.4f  mu_c_f=%.4f  mu_s_b=%.4f  mu_c_b=%.4f\n\n', theta_s1);

% ============================================================
% STAGE 2 – alpha, beta, d_KV_base (locale)
% ============================================================
if START_FROM_STAGE <= 2 || ~RESUME_CHECKPOINT || ~exist(checkpoint_files{2}, 'file')
    fprintf('=== STAGE 2 === alpha, beta, d_KV_base (locale) ===\n');

    vars_stage2 = [
        optimizableVariable('alpha',     [4800, 5800], 'Transform', 'none')
        optimizableVariable('beta',      [15, 28],     'Transform', 'none')
        optimizableVariable('d_KV_base', [0.015, 0.028], 'Transform', 'none')
    ];

    initial_stage2 = [
        5258.2, 21.3658, 0.02157
        5200,   21.0,    0.0210
        5300,   22.0,    0.0220
    ];

    costFun_s2 = @(x) cost_local(x, model, C_originale, f_opt, v_exp_opt, ...
                       w_freq, t_regime, maxSimTime, pause_between_sims, ...
                       maxBatchTime, max_consecutive_fails, tStart, ...
                       'stage', 2, 'mu_fixed', theta_s1);

    results_s2 = bayesopt(costFun_s2, vars_stage2, ...
        'MaxObjectiveEvaluations', 50, ...
        'UseParallel', false, ...
        'IsObjectiveDeterministic', true, ...
        'AcquisitionFunctionName', 'expected-improvement-per-second-plus', ...
        'ExplorationRatio', 0.35, ...         % fortemente locale
        'InitialX', array2table(initial_stage2, 'VariableNames',{'alpha','beta','d_KV_base'}), ...
        'Verbose', 1);

    theta_s2 = table2array(results_s2.XAtMinObjective);
    save(checkpoint_files{2}, 'theta_s2', 'results_s2');
else
    load(checkpoint_files{2}, 'theta_s2');
    fprintf('Stage 2 caricato da checkpoint\n');
end

fprintf('\nStage 2 completato:\n  alpha=%.1f  beta=%.4f  d_KV_base=%.5f\n\n', theta_s2);

% ============================================================
% STAGE 3 – SOLO C1_scale (locale, max 40 eval)
% ============================================================
if START_FROM_STAGE <= 3 || ~RESUME_CHECKPOINT || ~exist(checkpoint_files{3}, 'file')
    fprintf('=== STAGE 3 === SOLO C1_scale (locale) ===\n');

    vars_stage3 = optimizableVariable('C1_scale', [0.94, 1.08], 'Transform', 'none');

    C1_grid = [0.96; 0.98; 1.00; 1.01; 1.02; 1.03; 1.04; 1.05; 1.06; 1.07];
    grid_stage3 = C1_grid;

    costFun_s3 = @(x) cost_local(x, model, C_originale, f_opt, v_exp_opt, ...
                       w_freq, t_regime, maxSimTime, pause_between_sims, ...
                       maxBatchTime, max_consecutive_fails, tStart, ...
                       'stage', 3, 'mu_fixed', theta_s1, 'ab_dkvb_fixed', theta_s2);

    results_s3 = bayesopt(costFun_s3, vars_stage3, ...
        'MaxObjectiveEvaluations', 40, ...
        'UseParallel', false, ...
        'IsObjectiveDeterministic', true, ...
        'AcquisitionFunctionName', 'expected-improvement-per-second-plus', ...
        'ExplorationRatio', 0.3, ...          % molto locale
        'InitialX', array2table(grid_stage3, 'VariableNames',{'C1_scale'}), ...
        'Verbose', 1);

    theta_s3 = table2array(results_s3.XAtMinObjective);
    save(checkpoint_files{3}, 'theta_s3', 'results_s3');
else
    load(checkpoint_files{3}, 'theta_s3');
    fprintf('Stage 3 caricato da checkpoint\n');
end

% ============================================================
% RISULTATI FINALI
% ============================================================
mu_s_f_opt    = theta_s1(1);
mu_c_f_opt    = theta_s1(2);
mu_s_b_opt    = theta_s1(3);
mu_c_b_opt    = theta_s1(4);
alpha_opt     = theta_s2(1);
beta_opt      = theta_s2(2);
d_KV_base_opt = theta_s2(3);
C1_scale_opt  = theta_s3(1);
d_KV2_opt     = 0;

C1_eff_opt = C_originale(1) * C1_scale_opt;

fprintf('\n==========================================================\n');
fprintf('OTTIMIZZAZIONE LOCALE COMPLETATA\n');
fprintf('Tempo totale: %s\n', format_time_RC(toc(tStart)));
fprintf('Costo minimo finale: %.4f\n', results_s3.MinObjective);
fprintf('\nPARAMETRI OTTIMALI FINALI:\n');
fprintf('  mu_s_f    = %.4f\n', mu_s_f_opt);
fprintf('  mu_c_f    = %.4f\n', mu_c_f_opt);
fprintf('  mu_s_b    = %.4f\n', mu_s_b_opt);
fprintf('  mu_c_b    = %.4f\n', mu_c_b_opt);
fprintf('  alpha     = %.1f   (v_sc ≈ %.2f mm/s)\n', alpha_opt, sqrt(1/(2*alpha_opt))*1e3);
fprintf('  beta      = %.4f\n', beta_opt);
fprintf('  d_KV_base = %.5f\n', d_KV_base_opt);
fprintf('  d_KV2     = 0\n');
fprintf('  C1_scale  = %.4f   (C1 = %.4e)\n', C1_scale_opt, C1_eff_opt);
fprintf('==========================================================\n\n');

% Salvataggio nel workspace
mu_params_opt = [mu_s_f_opt mu_c_f_opt mu_s_b_opt mu_c_b_opt alpha_opt beta_opt];
d_KV_vec_opt  = [d_KV_base_opt 0];
C_opt         = C_originale; C_opt(1) = C1_eff_opt;

assignin('base', 'mu_params_optimal', mu_params_opt);
assignin('base', 'd_KV_vec_optimal',  d_KV_vec_opt);
assignin('base', 'C_optimal',         C_opt);

% ============================================================
% SWEEP FINALE + PLOT
% ============================================================
fprintf('Esecuzione sweep finale...\n');
assignin('base', 'mu_params', mu_params_opt);
assignin('base', 'd_KV_vec',  d_KV_vec_opt);
assignin('base', 'C',         C_opt);

vSys_mean_reg = zeros(Nf_sweep, 1);
for k = 1:Nf_sweep
    omega_k = 2*pi*f_vec(k);
    tau_k   = 1/(2.5*omega_k);
    assignin('base','omega', omega_k);
    assignin('base','tau', tau_k);
    try
        simOut = sim(model);
        t = simOut.q.time(:);
        raw = simOut.q.signals.values;
        q_mat = squeeze(raw);
        if size(q_mat,1)==2
            x1 = q_mat(1,:)'; x2 = q_mat(2,:)';
        else
            x1 = q_mat(:,1); x2 = q_mat(:,2);
        end
        dt = mean(diff(t));
        v = 0.5 * (diff(x1)/dt + diff(x2)/dt);
        vSys_mean_reg(k) = 1e3 * mean(v(t(2:end) >= t_regime));
        fprintf('  f=%5.1f Hz → vSys = %6.2f mm/s\n', f_vec(k), vSys_mean_reg(k));
    catch
        vSys_mean_reg(k) = NaN;
    end
end

set_param(model, 'FastRestart', 'off');
assignin('base', 'C', C_originale);

v_exp_all = interp1(f_exp, v_exp, f_vec, 'linear', 'extrap');
rmse_global = sqrt(mean((vSys_mean_reg - v_exp_all).^2, 'omitnan'));

fprintf('\nRMSE globale finale: %.3f mm/s\n', rmse_global);

plot_results_RC(f_vec, vSys_mean_reg, f_exp, v_exp, ...
    mu_s_f_opt, mu_c_f_opt, mu_s_b_opt, mu_c_b_opt, ...
    alpha_opt, beta_opt, d_KV_base_opt, 0, C1_scale_opt, C_opt, rmse_global);

fig_dir = '.fig';
if ~exist(fig_dir,'dir'), mkdir(fig_dir); end
saveas(gcf, fullfile(fig_dir, 'confronto_sim_vs_exp_locale.fig'));
saveas(gcf, fullfile(fig_dir, 'confronto_sim_vs_exp_locale.png'));

print_error_analysis(f_vec, vSys_mean_reg, f_exp, v_exp, rmse_global, ...
    mu_s_f_opt, mu_c_f_opt, mu_s_b_opt, mu_c_b_opt, alpha_opt, beta_opt, ...
    d_KV_base_opt, 0, C1_scale_opt);

fprintf('Ottimizzazione locale terminata.\n');

end


% ==============================================================
% FUNZIONE DI COSTO LOCALE (esplorazione ristretta)
% ==============================================================
function J = cost_local(x, model, C_orig, f_opt, v_exp_opt, w_freq, ...
          t_regime, maxSimTime, pause_bs, maxBatch, max_consec_fails, tStart, varargin)

persistent evalCount minCost
if isempty(evalCount), evalCount=0; minCost=inf; end
evalCount = evalCount + 1;

p = inputParser;
addParameter(p, 'stage', 1);
addParameter(p, 'mu_fixed', []);
addParameter(p, 'ab_dkvb_fixed', []);
parse(p, varargin{:});
stage = p.Results.stage;

try
    if stage == 1
        mu_s_f_v = x.mu_s_f; mu_c_f_v = x.mu_c_f;
        mu_s_b_v = x.mu_s_b; mu_c_b_v = x.mu_c_b;
        alpha_v = 5258; beta_v = 21.37; d_KV_base_v = 0.0216; d_KV2_v = 0; C1_scale_v = 1.0;
    elseif stage == 2
        mu_s_f_v = p.Results.mu_fixed(1); mu_c_f_v = p.Results.mu_fixed(2);
        mu_s_b_v = p.Results.mu_fixed(3); mu_c_b_v = p.Results.mu_fixed(4);
        alpha_v = x.alpha; beta_v = x.beta; d_KV_base_v = x.d_KV_base;
        d_KV2_v = 0; C1_scale_v = 1.0;
    else
        mu_s_f_v = p.Results.mu_fixed(1); mu_c_f_v = p.Results.mu_fixed(2);
        mu_s_b_v = p.Results.mu_fixed(3); mu_c_b_v = p.Results.mu_fixed(4);
        alpha_v = p.Results.ab_dkvb_fixed(1); beta_v = p.Results.ab_dkvb_fixed(2);
        d_KV_base_v = p.Results.ab_dkvb_fixed(3);
        C1_scale_v = x.C1_scale; d_KV2_v = 0;
    end

    if any([mu_s_f_v mu_c_f_v mu_s_b_v mu_c_b_v alpha_v beta_v d_KV_base_v C1_scale_v] <= 0) || ...
       mu_c_f_v >= mu_s_f_v || mu_c_b_v >= mu_s_b_v
        J = 1e6; return;
    end

    mu_params_v = [mu_s_f_v mu_c_f_v mu_s_b_v mu_c_b_v alpha_v beta_v];
    d_KV_vec_v  = [d_KV_base_v d_KV2_v];
    C_eff_v     = C_orig; C_eff_v(1) = C_orig(1)*C1_scale_v;

    assignin('base','mu_params', mu_params_v);
    assignin('base','d_KV_vec', d_KV_vec_v);
    assignin('base','C', C_eff_v);

    Nf_loc = numel(f_opt);
    vSim = nan(Nf_loc,1);

    for k = 1:Nf_loc
        omega_k = 2*pi*f_opt(k);
        tau_k   = 1/(2.5*omega_k);
        assignin('base','omega', omega_k);
        assignin('base','tau', tau_k);

        try
            simOut = sim(model);
            t = simOut.q.time(:);
            raw = simOut.q.signals.values;
            q_mat = squeeze(raw);
            if size(q_mat,1)==2
                x1s = q_mat(1,:)'; x2s = q_mat(2,:)';
            else
                x1s = q_mat(:,1); x2s = q_mat(:,2);
            end
            dt = mean(diff(t));
            v1 = [0; diff(x1s)/dt];
            v2 = [0; diff(x2s)/dt];
            ir = t >= t_regime;
            vSim(k) = 1e3 * mean(0.5*(v1(ir)+v2(ir)));
        catch
            vSim(k) = NaN;
        end
        pause(pause_bs);
    end

    fail = isnan(vSim);
    if sum(~fail) < 3
        J = 1e6; return;
    end
    if any(fail)
        vSim(fail) = interp1(f_opt(~fail), vSim(~fail), f_opt(fail), 'linear', 'extrap');
    end

    err   = vSim - v_exp_opt;
    J_fit = sqrt( sum(w_freq(:).*err.^2) / sum(w_freq(:)) );
    mae   = sum(w_freq(:).*abs(err)) / sum(w_freq(:));

    phys = 0;
    if C1_scale_v < 0.93 || C1_scale_v > 1.09
        phys = phys + 0.5*abs(C1_scale_v-1.0);
    end

    J = J_fit + 0.45*mae + phys;

    if J < minCost
        minCost = J;
        fprintf('[%s] Stage %d Eval %3d | *** NUOVO MIN ***  RMSE=%.2f  J=%.3f  C1s=%.4f\n', ...
            format_time_RC(toc(tStart)), stage, evalCount, sqrt(mean(err.^2)), J, C1_scale_v);
    end

catch
    J = 1e6;
end

end


% ==============================================================
% FUNZIONI AUSILIARIE (invariate)
% ==============================================================
function plot_results_RC(f_vec, vSys_mean_reg, f_exp, v_exp, ...
    mu_s_f, mu_c_f, mu_s_b, mu_c_b, alpha, beta, ...
    d_KV_base, d_KV2, C1_scale, C_opt, rmse_global)

    colorSim=[0 0.45 0.74]; colorExp=[0.85 0.33 0.1]; colorLine=[0.4 0.4 0.4];
    v_sc=sqrt(1/(2*alpha))*1e3;
    figure('Name','Confronto Sim vs Exp - Locale','Color','w','Position',[200 100 1250 720]);
    hold on; grid on; box on;
    plot(f_vec,vSys_mean_reg,'--','Color',colorLine,'LineWidth',1.6,'DisplayName','Simulation Trend');
    scatter(f_vec,vSys_mean_reg,110,colorSim,'filled','o','MarkerEdgeColor','k','LineWidth',1.3,'DisplayName','Simulation');
    scatter(f_exp,v_exp,130,colorExp,'filled','s','MarkerEdgeColor','k','LineWidth',1.3,'DisplayName','Experiments');
    xlabel('Frequency [Hz]','FontSize',13,'FontWeight','bold');
    ylabel('Average Speed [mm/s]','FontSize',13,'FontWeight','bold');
    title(sprintf(['2DOF + RC + KV(ω) + C1_scale\n' ...
                   '\\mu=[%.4f, %.4f, %.4f, %.4f]  \\alpha=%.1f (v_{sc}=%.2f)  \\beta=%.2f\n' ...
                   'd_{KV,b}=%.5f  d_{KV2}=0  C1_{scale}=%.4f  RMSE=%.2f mm/s'], ...
          mu_s_f,mu_c_f,mu_s_b,mu_c_b,alpha,v_sc,beta,d_KV_base,C1_scale,rmse_global), ...
          'FontSize',10,'FontWeight','bold');
    legend('Location','best','FontSize',11);
    hold off;
end

function print_error_analysis(f_vec, vSys_mean_reg, f_exp, v_exp, rmse_global, ...
    mu_s_f, mu_c_f, mu_s_b, mu_c_b, alpha, beta, d_KV_base, d_KV2, C1_scale)
    vi = interp1(f_exp,v_exp,f_vec,'linear','extrap');
    es = vSys_mean_reg - vi(:);
    ea = abs(es);
    er = 100*ea./max(abs(vi(:)),1);
    fprintf('\n========== ANALISI ERRORE LOCALE ==========\n');
    fprintf('RMSE globale: %.3f mm/s\n', rmse_global);
    fprintf('Err. medio:   %.3f mm/s | Err. max: %.3f mm/s\n', mean(ea,'omitnan'), max(ea));
    fprintf('Err. rel. medio: %.2f%% | Err. rel. max: %.2f%%\n\n', mean(er,'omitnan'), max(er));
    fprintf('Parametri:\n  mu=[%.4f %.4f %.4f %.4f]  alpha=%.1f  beta=%.4f\n', ...
            mu_s_f,mu_c_f,mu_s_b,mu_c_b,alpha,beta);
    fprintf('  d_KV_base=%.5f  C1_scale=%.4f\n', d_KV_base, C1_scale);
end

function s = format_time_RC(t)
    if t<60, s=sprintf('%.0fs',t);
    elseif t<3600, s=sprintf('%dm%02ds',floor(t/60),round(mod(t,60)));
    else, s=sprintf('%dh%02dm',floor(t/3600),floor(mod(t/3600)/60)); end
end