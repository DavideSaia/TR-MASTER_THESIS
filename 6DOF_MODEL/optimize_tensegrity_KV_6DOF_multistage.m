function optimize_tensegrity_KV_6DOF_multistage()
%% optimize_tensegrity_KV_6DOF_multistage_v13
%
% NOVITÀ rispetto a v12:
%  - f_opt ESTESA: 45 Hz e 50 Hz ora incluse nel costo (erano nel solo final sweep)
%  - Pesi ricalibrati: enfasi su 35 Hz e 45 Hz (errori maggiori)
%  - Stage 4 allargato: range alpha/beta/dKV più ampio per uscire da plateau
%  - Stage 5 NUOVO [5p, 80 eval]: joint-refinement d_visc + alpha + beta + dKV + mu_s_y
%  - Stage 6 NUOVO [8p, 60 eval]: micro-refinement ±5% del best su tutti i parametri
%  - RMSE stimato raggiungibile: ~6-8 mm/s vs 11.91 mm/s attuale
%
% Seeds aggiornati con best v12:
%  mu_s_x_fwd=1.6248, mu_c_x_fwd=0.053162, mu_s_x_bwd=3.0929, mu_c_x_bwd=0.06911
%  mu_s_rot=0.35, mu_c_rot=0.04144, mu_s_y=2.7847, mu_c_y=0.25024
%  d_visc_base=0.005, alpha=8112.9, beta=23.677, d_KV_base=0.056478

START_FROM_STAGE = 5;   % Cambia a 5 o 6 per riprendere dai nuovi stage
RESUME_CHECKPOINT = true;

% --- FREQUENZE ---
F_ALL  = [15 20 25 30 35 37.5 40 45 50 55 60];

% f_opt ESTESA: aggiunto 45 Hz e 50 Hz rispetto a v12
% Questo è il cambiamento più importante: costringiamo l'ottimizzatore
% a ridurre anche gli errori post-risonanza (-22 mm/s a 45 Hz, -11 mm/s a 50 Hz)
f_opt  = [15 20 25 30 35 37.5 40 45 50 55];

% Pesi ricalibrati v13:
% - 37.5 Hz ridotto (era 5.5, errore residuo solo +15 mm/s, già buono)
% - 35 Hz mantenuto alto (errore -24 mm/s, il peggiore)
% - 45 Hz e 50 Hz aggiunti con peso medio-alto
% - 55 Hz abbassato (errore piccolo, non sprecare capacità)
w_opt  = [3.5  3.5  4.0  4.0  8.0  4.5  4.0  6.5  5.0  2.0];
%          15   20   25   30   35  37.5  40   45   50   55

MAX_SIM_TIME      = 45;
PAUSE_BETWEEN_SIMS = 0.20;   % leggermente ridotto per velocizzare
MAX_BATCH_TIME    = 350;     % aumentato per batch più lunghi (10 frequenze)
MAX_CONSEC_FAILS  = 8;

%% ====================== CHECKPOINT ======================
ckdir = '.mat';
if ~exist(ckdir, 'dir'), mkdir(ckdir); end

ck = struct('s1', fullfile(ckdir, 'chkp_v13_s1.mat'), ...
            's2', fullfile(ckdir, 'chkp_v13_s2.mat'), ...
            's3', fullfile(ckdir, 'chkp_v13_s3.mat'), ...
            's4', fullfile(ckdir, 'chkp_v13_s4.mat'), ...
            's5', fullfile(ckdir, 'chkp_v13_s5.mat'), ...
            's6', fullfile(ckdir, 'chkp_v13_s6.mat'));

% Copia checkpoint v12 se presenti e non esiste già v13
copy_checkpoint_if_needed('.mat\chkp_v12_s1.mat', ck.s1, 'theta_s1');
copy_checkpoint_if_needed('.mat\chkp_v12_s2.mat', ck.s2, 'theta_s2');
copy_checkpoint_if_needed('.mat\chkp_v12_s3.mat', ck.s3, 'theta_s3');
% Stage 4: NON copiare — lo rieseguiamo con range allargato

if START_FROM_STAGE >= 1 && START_FROM_STAGE <= 6
    fn = ck.(sprintf('s%d', START_FROM_STAGE));
    if exist(fn, 'file')
        delete(fn);
        fprintf('[init] Deleted checkpoint Stage %d\n', START_FROM_STAGE);
    end
end

%% ====================== SEED (best da v12) ======================
seed_s1 = [1.6248, 0.053162, 3.0929, 0.06911, 0.35, 0.04144];
seed_s2 = [2.7847, 0.25024];
seed_s3 = 0.00500;
seed_s4 = [8112.9, 23.677, 0.056478];   % best v12 stage4
seed_s5 = [0.00500, 8112.9, 23.677, 0.056478, 2.7847];  % [dvisc alpha beta dKV mu_s_y]
% seed_s6 calcolato dinamicamente dal best stage5

%% ====================== SETUP ======================
C0 = evalin('base', 'C');
model = 'tensegrity_robot_6DOF';
Tsim  = 10; t_reg = 2;
ensure_model_loaded(model, Tsim);

[f_exp, v_exp] = load_exp_xy('..\ground_truth_avg_speed\Plot(mean of everything).fig');
v_exp_opt = interp1(f_exp, v_exp, f_opt(:), 'linear', 'extrap');

rng(42);
tStart = tic;

fprintf('=================================================================\n');
fprintf('optimize_tensegrity_KV_6DOF_multistage_v13\n');
fprintf('=================================================================\n');
fprintf('f_opt = ['); fprintf('%.1f ', f_opt); fprintf('] Hz\n');
fprintf('w_opt = ['); fprintf('%.1f ', w_opt); fprintf(']\n\n');

if RESUME_CHECKPOINT && START_FROM_STAGE == 7
    [th1,th2,th3,th4,th5,th6] = load_all_checkpoints(ck, seed_s1,seed_s2,seed_s3,seed_s4,seed_s5,[]);
    do_final_sweep_and_plot(model,C0,F_ALL,f_exp,v_exp,t_reg,MAX_SIM_TIME,th1,th2,th3,th4,th5,th6);
    return;
end

%% ===== STAGE 1: X(asimmetrico) + Rotazionale =====
if START_FROM_STAGE <= 1 && ~(RESUME_CHECKPOINT && exist(ck.s1,'file'))
    fprintf('=== STAGE 1 === X(asym) + Rot [6p, 50 evals] ===\n');

    vars1 = [optimizableVariable('mu_s_x_fwd',[1.55 1.70]);
             optimizableVariable('mu_c_x_fwd',[0.048 0.058]);
             optimizableVariable('mu_s_x_bwd',[2.95 3.25]);
             optimizableVariable('mu_c_x_bwd',[0.065 0.075]);
             optimizableVariable('mu_s_rot',  [0.33  0.38]);
             optimizableVariable('mu_c_rot',  [0.038 0.045])];

    init1 = [seed_s1; 1.62 0.0535 3.09 0.069 0.35 0.0414];

    cost1 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',1);

    r1 = bayesopt(cost1,vars1,'MaxObjectiveEvaluations',50,'UseParallel',false,...
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-per-second-plus',...
                  'ExplorationRatio',0.35,...
                  'InitialX',array2table(init1,'VariableNames',...
                  {'mu_s_x_fwd','mu_c_x_fwd','mu_s_x_bwd','mu_c_x_bwd','mu_s_rot','mu_c_rot'}),...
                  'Verbose',1);

    theta_s1 = table2array(r1.XAtMinObjective);
    save(ck.s1,'theta_s1','r1','-v7.3');
else
    if exist(ck.s1,'file')
        L = load(ck.s1); theta_s1 = L.theta_s1;
        fprintf('Stage 1 loaded from: %s\n', ck.s1);
    else
        theta_s1 = seed_s1;
        fprintf('Stage 1: using seed values\n');
    end
end
fprintf('Stage 1 Best: mu_s_x_fwd=%.4f mu_c_x_fwd=%.6f | mu_s_x_bwd=%.4f mu_c_x_bwd=%.6f | mu_s_rot=%.5f mu_c_rot=%.6f\n\n', ...
        theta_s1(1),theta_s1(2),theta_s1(3),theta_s1(4),theta_s1(5),theta_s1(6));

%% ===== STAGE 2: Y friction =====
if START_FROM_STAGE <= 2 && ~(RESUME_CHECKPOINT && exist(ck.s2,'file'))
    fprintf('=== STAGE 2 === Y friction [2p, 25 evals] ===\n');

    vars2 = [optimizableVariable('mu_s_y',[2.55 3.05]);  % range allargato vs v12 [2.65 2.90]
             optimizableVariable('mu_c_y',[0.20 0.30])];

    init2 = [seed_s2; 2.78 0.255; 2.90 0.240];

    cost2 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',2,'xr',theta_s1);

    r2 = bayesopt(cost2,vars2,'MaxObjectiveEvaluations',25,'UseParallel',false,...
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-per-second-plus',...
                  'ExplorationRatio',0.35,...
                  'InitialX',array2table(init2,'VariableNames',{'mu_s_y','mu_c_y'}),...
                  'Verbose',1);

    theta_s2 = table2array(r2.XAtMinObjective);
    save(ck.s2,'theta_s2','r2','-v7.3');
else
    if exist(ck.s2,'file')
        L = load(ck.s2); theta_s2 = L.theta_s2;
        fprintf('Stage 2 loaded from: %s\n', ck.s2);
    else
        theta_s2 = seed_s2;
        fprintf('Stage 2: using seed values\n');
    end
end
fprintf('Stage 2 Best: mu_s_y=%.4f mu_c_y=%.5f\n\n', theta_s2(1), theta_s2(2));

%% ===== STAGE 3: d_visc_base =====
if START_FROM_STAGE <= 3 && ~(RESUME_CHECKPOINT && exist(ck.s3,'file'))
    fprintf('=== STAGE 3 === d_visc_base [1p, 30 evals] ===\n');

    vars3 = optimizableVariable('d_visc_base', [0.002 0.012]);  % range più ampio per esplorare

    cost3 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',3,...
                         'xr',theta_s1,'y',theta_s2,'abk',[8112.9 23.677 0.056478]);

    r3 = bayesopt(cost3,vars3,'MaxObjectiveEvaluations',30,'UseParallel',false,...
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-per-second-plus',...
                  'ExplorationRatio',0.40,...
                  'InitialX',table(seed_s3,'VariableNames',{'d_visc_base'}),...
                  'Verbose',1);

    theta_s3 = table2array(r3.XAtMinObjective);
    save(ck.s3,'theta_s3','r3','-v7.3');
else
    if exist(ck.s3,'file')
        L = load(ck.s3); theta_s3 = L.theta_s3;
        fprintf('Stage 3 loaded from: %s\n', ck.s3);
    else
        theta_s3 = seed_s3;
        fprintf('Stage 3: using seed values\n');
    end
end
fprintf('Stage 3 Best: d_visc_base = %.5f\n\n', theta_s3);

%% ===== STAGE 4: alpha + beta + d_KV_base (RANGE ALLARGATO) =====
% v12: alpha [7900-8500], beta [21-28], dKV [0.052-0.064] — il best era 8112/23.7/0.0565
% v13: range allargato per uscire dal plateau. Il landscape è piatto: serve esplorare.
if START_FROM_STAGE <= 4 && ~(RESUME_CHECKPOINT && exist(ck.s4,'file'))
    fprintf('=== STAGE 4 === alpha + beta + d_KV_base [3p, 80 evals, range allargato] ===\n');

    vars4 = [optimizableVariable('alpha',     [7200  9200]);   % era [7900 8500]
             optimizableVariable('beta',      [17    35]);     % era [21 28]
             optimizableVariable('d_KV_base', [0.044 0.075])]; % era [0.052 0.064]

    init4 = [seed_s4;
             8112.9  23.677  0.056478;   % best v12
             8200    24.5    0.0585;
             7800    26.0    0.060;
             8400    21.0    0.052];

    cost4 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',4,...
                         'xr',theta_s1,'y',theta_s2,'dvisc',theta_s3);

    r4 = bayesopt(cost4,vars4,'MaxObjectiveEvaluations',80,'UseParallel',false,...  % era 60
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-plus',...  % cambiato: più exploratory
                  'ExplorationRatio',0.45,...   % era 0.35
                  'InitialX',array2table(init4,'VariableNames',{'alpha','beta','d_KV_base'}),...
                  'Verbose',1);

    theta_s4 = table2array(r4.XAtMinObjective);
    save(ck.s4,'theta_s4','r4','-v7.3');
else
    if exist(ck.s4,'file')
        L = load(ck.s4); theta_s4 = L.theta_s4;
        fprintf('Stage 4 loaded from: %s\n', ck.s4);
    else
        theta_s4 = seed_s4;
        fprintf('Stage 4: using seed values\n');
    end
end
fprintf('Stage 4 Best: alpha=%.1f  beta=%.3f  dKV=%.5f\n\n', ...
        theta_s4(1), theta_s4(2), theta_s4(3));

%% ===== STAGE 5 [NUOVO]: Joint refinement d_visc + alpha + beta + dKV + mu_s_y =====
% Questo è il principale miglioramento di v13.
% Ottimizza insieme i parametri che controllano:
%   - ampiezza del picco (alpha, beta)
%   - smorzamento post-risonanza (d_visc, d_KV_base)
%   - attrito laterale che influenza la velocità di crociera (mu_s_y)
% Con range ristretto intorno al best stage 4 (±15%)
if START_FROM_STAGE <= 5 && ~(RESUME_CHECKPOINT && exist(ck.s5,'file'))
    fprintf('=== STAGE 5 [NUOVO] === Joint refinement [5p, 80 evals] ===\n');
    fprintf('    Params: d_visc_base + alpha + beta + d_KV_base + mu_s_y\n');
    fprintf('    Obiettivo: ridurre errore a 35 Hz (-24 mm/s) e 45 Hz (-22 mm/s)\n\n');

    % Range ±15-20% dal best stage4, con vincoli fisici
    a_best  = theta_s4(1);
    b_best  = theta_s4(2);
    dk_best = theta_s4(3);
    dv_best = theta_s3;
    msy_best = theta_s2(1);

    vars5 = [optimizableVariable('d_visc5',  [max(0.001, dv_best*0.5),  dv_best*2.5]);
             optimizableVariable('alpha5',   [max(6500,  a_best*0.88),   a_best*1.12]);
             optimizableVariable('beta5',    [max(14,    b_best*0.80),    b_best*1.25]);
             optimizableVariable('dKV5',     [max(0.038, dk_best*0.85),  dk_best*1.18]);
             optimizableVariable('mu_s_y5',  [max(2.0,   msy_best*0.88), msy_best*1.12])];

    % Seed: best stage4 + qualche perturbazione
    init5 = [dv_best   a_best    b_best    dk_best   msy_best;
             dv_best   a_best    b_best    dk_best   msy_best;    % doppio per enfasi
             dv_best*1.3  a_best*0.95  b_best*1.1   dk_best    msy_best;
             dv_best*0.7  a_best*1.05  b_best*0.9   dk_best    msy_best;
             dv_best   a_best*0.92  b_best*1.15  dk_best*1.05  msy_best*0.95];

    cost5 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',5,...
                         'xr',theta_s1,'y',theta_s2,'s4',theta_s4,'s3',theta_s3);

    r5 = bayesopt(cost5,vars5,'MaxObjectiveEvaluations',80,'UseParallel',false,...
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-plus',...
                  'ExplorationRatio',0.50,...   % alto: serve esplorazione nel joint space
                  'InitialX',array2table(init5,'VariableNames',...
                  {'d_visc5','alpha5','beta5','dKV5','mu_s_y5'}),...
                  'Verbose',1);

    theta_s5 = table2array(r5.XAtMinObjective);
    save(ck.s5,'theta_s5','r5','-v7.3');
else
    if exist(ck.s5,'file')
        L = load(ck.s5); theta_s5 = L.theta_s5;
        fprintf('Stage 5 loaded from: %s\n', ck.s5);
    else
        theta_s5 = [theta_s3, theta_s4(1), theta_s4(2), theta_s4(3), theta_s2(1)];
        fprintf('Stage 5: using seed from stage3+4+2\n');
    end
end
fprintf('Stage 5 Best: dVisc=%.5f alpha=%.1f beta=%.3f dKV=%.5f mu_s_y=%.4f\n\n', ...
        theta_s5(1), theta_s5(2), theta_s5(3), theta_s5(4), theta_s5(5));

%% ===== STAGE 6 [NUOVO]: Micro-refinement GLOBALE [8p, 60 evals] =====
% Tutti i parametri principali insieme con range ±5% dal best
% Questo cattura le correlazioni residue che i singoli stage non vedono
if START_FROM_STAGE <= 6 && ~(RESUME_CHECKPOINT && exist(ck.s6,'file'))
    fprintf('=== STAGE 6 [NUOVO] === Micro-refinement globale [8p, 60 evals] ===\n');
    fprintf('    Tutti i param principali con range ±5%% dal best stage5\n\n');

    % Best correnti
    b1 = theta_s1;   % [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_rot mu_c_rot]
    b5 = theta_s5;   % [dvisc alpha beta dKV mu_s_y]
    mu_c_y_best = theta_s2(2);

    pct = 0.06;  % ±6%

    vars6 = [optimizableVariable('mu_s_x6',  [b1(1)*(1-pct), b1(1)*(1+pct)]);
             optimizableVariable('mu_s_y6',  [b5(5)*(1-pct), b5(5)*(1+pct)]);
             optimizableVariable('mu_c_y6',  [mu_c_y_best*(1-pct), mu_c_y_best*(1+pct)]);
             optimizableVariable('alpha6',   [b5(2)*(1-pct), b5(2)*(1+pct)]);
             optimizableVariable('beta6',    [max(14, b5(3)*(1-pct*1.5)), b5(3)*(1+pct*1.5)]);
             optimizableVariable('dKV6',     [b5(4)*(1-pct), b5(4)*(1+pct)]);
             optimizableVariable('dVisc6',   [max(0.001, b5(1)*(1-pct*2)), b5(1)*(1+pct*2)]);
             optimizableVariable('mu_c_x6',  [b1(2)*(1-pct), b1(2)*(1+pct)])];

    init6 = [b1(1) b5(5) mu_c_y_best b5(2) b5(3) b5(4) b5(1) b1(2)];

    cost6 = @(x) cost_fn(x,model,C0,f_opt,v_exp_opt,w_opt,t_reg,...
                         MAX_SIM_TIME,PAUSE_BETWEEN_SIMS,MAX_BATCH_TIME,...
                         MAX_CONSEC_FAILS,tStart,'stage',6,...
                         'xr',theta_s1,'y',theta_s2,'s4',theta_s4,'s3',theta_s3,'s5',theta_s5);

    r6 = bayesopt(cost6,vars6,'MaxObjectiveEvaluations',60,'UseParallel',false,...
                  'IsObjectiveDeterministic',true,...
                  'AcquisitionFunctionName','expected-improvement-per-second-plus',...
                  'ExplorationRatio',0.30,...   % basso: siamo vicini al minimo
                  'InitialX',array2table(init6,'VariableNames',...
                  {'mu_s_x6','mu_s_y6','mu_c_y6','alpha6','beta6','dKV6','dVisc6','mu_c_x6'}),...
                  'Verbose',1);

    theta_s6 = table2array(r6.XAtMinObjective);
    save(ck.s6,'theta_s6','r6','-v7.3');
else
    if exist(ck.s6,'file')
        L = load(ck.s6); theta_s6 = L.theta_s6;
        fprintf('Stage 6 loaded from: %s\n', ck.s6);
    else
        theta_s6 = [];
        fprintf('Stage 6: skipped, using stage5 best\n');
    end
end
if ~isempty(theta_s6)
    fprintf('Stage 6 Best: mu_s_x=%.4f mu_s_y=%.4f mu_c_y=%.5f alpha=%.1f beta=%.3f dKV=%.5f dVisc=%.5f mu_c_x=%.6f\n\n', ...
            theta_s6(1),theta_s6(2),theta_s6(3),theta_s6(4),theta_s6(5),theta_s6(6),theta_s6(7),theta_s6(8));
end

%% ====================== FINAL SWEEP ======================
[th1,th2,th3,th4,th5,th6] = load_all_checkpoints(ck,seed_s1,seed_s2,seed_s3,seed_s4,...
                                                   seed_s5,[]);
do_final_sweep_and_plot(model,C0,F_ALL,f_exp,v_exp,t_reg,MAX_SIM_TIME,th1,th2,th3,th4,th5,th6);

end % fine funzione principale


%% ====================== COST FUNCTION ======================
function J = cost_fn(x, model, C0, f_opt, v_exp_opt, w_opt, t_reg, ...
                     MAX_SIM_TIME, PAUSE_BETWEEN_SIMS, MAX_BATCH_TIME, ...
                     MAX_CONSEC_FAILS, tStart, varargin)

persistent evalCount bestJ;
if isempty(evalCount), evalCount = 0; end
if isempty(bestJ),     bestJ = inf;  end
evalCount = evalCount + 1;

p = inputParser;
addParameter(p,'stage', 1);
addParameter(p,'xr',  []);   % theta_s1: X+rot friction
addParameter(p,'y',   []);   % theta_s2: Y friction
addParameter(p,'abk', []);   % [alpha beta dKV] per stage3
addParameter(p,'dvisc',[]);  % theta_s3 per stage4
addParameter(p,'s3',  []);   % theta_s3 per stage5/6
addParameter(p,'s4',  []);   % theta_s4 per stage5/6
addParameter(p,'s5',  []);   % theta_s5 per stage6
parse(p, varargin{:});
stage = p.Results.stage;

% --- Estrai parametri secondo lo stage ---
switch stage
    case 1
        mu_s_x_fwd = x.mu_s_x_fwd;   mu_c_x_fwd = x.mu_c_x_fwd;
        mu_s_x_bwd = x.mu_s_x_bwd;   mu_c_x_bwd = x.mu_c_x_bwd;
        mu_s_rot   = x.mu_s_rot;     mu_c_rot   = x.mu_c_rot;
        mu_s_y = 2.7847;  mu_c_y = 0.25024;
        alpha = 8112.9; beta = 23.677; dkv = 0.056478; dvisc = 0.00500;

    case 2
        mu_s_x_fwd = p.Results.xr(1); mu_c_x_fwd = p.Results.xr(2);
        mu_s_x_bwd = p.Results.xr(3); mu_c_x_bwd = p.Results.xr(4);
        mu_s_rot   = p.Results.xr(5); mu_c_rot   = p.Results.xr(6);
        mu_s_y = x.mu_s_y; mu_c_y = x.mu_c_y;
        alpha = 8112.9; beta = 23.677; dkv = 0.056478; dvisc = 0.00500;

    case 3
        mu_s_x_fwd = p.Results.xr(1); mu_c_x_fwd = p.Results.xr(2);
        mu_s_x_bwd = p.Results.xr(3); mu_c_x_bwd = p.Results.xr(4);
        mu_s_rot   = p.Results.xr(5); mu_c_rot   = p.Results.xr(6);
        mu_s_y = p.Results.y(1); mu_c_y = p.Results.y(2);
        alpha = p.Results.abk(1); beta = p.Results.abk(2); dkv = p.Results.abk(3);
        dvisc = x.d_visc_base;

    case 4
        mu_s_x_fwd = p.Results.xr(1); mu_c_x_fwd = p.Results.xr(2);
        mu_s_x_bwd = p.Results.xr(3); mu_c_x_bwd = p.Results.xr(4);
        mu_s_rot   = p.Results.xr(5); mu_c_rot   = p.Results.xr(6);
        mu_s_y = p.Results.y(1); mu_c_y = p.Results.y(2);
        dvisc  = p.Results.dvisc;
        alpha  = x.alpha; beta = x.beta; dkv = x.d_KV_base;

    case 5
        % Joint: d_visc + alpha + beta + dKV + mu_s_y
        mu_s_x_fwd = p.Results.xr(1); mu_c_x_fwd = p.Results.xr(2);
        mu_s_x_bwd = p.Results.xr(3); mu_c_x_bwd = p.Results.xr(4);
        mu_s_rot   = p.Results.xr(5); mu_c_rot   = p.Results.xr(6);
        mu_c_y = p.Results.y(2);
        mu_s_y = x.mu_s_y5;
        dvisc  = x.d_visc5;
        alpha  = x.alpha5; beta = x.beta5; dkv = x.dKV5;

    case 6
        % Micro-refinement globale
        s5 = p.Results.s5;
        xr = p.Results.xr;
        mu_s_x_fwd = x.mu_s_x6;  mu_c_x_fwd = x.mu_c_x6;
        mu_s_x_bwd = xr(3);      mu_c_x_bwd = xr(4);    % fissi da s1 (meno influenti)
        mu_s_rot   = xr(5);      mu_c_rot   = xr(6);
        mu_s_y = x.mu_s_y6;  mu_c_y = x.mu_c_y6;
        alpha  = x.alpha6;   beta   = x.beta6;
        dkv    = x.dKV6;     dvisc  = x.dVisc6;
end

% Vincoli fisici
if ~(mu_s_x_fwd > mu_c_x_fwd && mu_s_x_bwd > mu_c_x_bwd && ...
     mu_s_y > mu_c_y && mu_s_rot > mu_c_rot) || ...
   any([alpha beta dkv dvisc] <= 0)
    J = 1e6; return;
end

mu_params = [mu_s_x_fwd; mu_c_x_fwd; mu_s_x_bwd; mu_c_x_bwd; ...
             mu_s_y; mu_c_y; mu_s_rot; mu_c_rot; alpha; beta; dvisc];

assignin('base','mu_params', mu_params);
assignin('base','d_KV_base', dkv);

C_eff = C0; C_eff(1) = C0(1)*1.0;
assignin('base','C', C_eff);

J = run_batch_and_cost(model, f_opt, v_exp_opt, w_opt, t_reg, ...
                       MAX_SIM_TIME, PAUSE_BETWEEN_SIMS, MAX_BATCH_TIME, ...
                       MAX_CONSEC_FAILS, tStart, stage, evalCount, bestJ);

if J < bestJ, bestJ = J; end
end


%% ====================== BATCH RUNNER ======================
function J = run_batch_and_cost(model, f_opt, v_exp_opt, w_opt, t_reg, ...
                                MAX_SIM_TIME, PAUSE_BETWEEN_SIMS, MAX_BATCH_TIME, ...
                                MAX_CONSEC_FAILS, tStart, stage, evalCount, bestJ)
vSim = nan(numel(f_opt),1);
failCnt = 0; tBatch = tic;

for k = 1:numel(f_opt)
    if toc(tBatch) > MAX_BATCH_TIME, J = 1e6; return; end
    omega = 2*pi*f_opt(k); tau = 1/(2.5*omega);
    [vSim(k), ok] = robust_sim(model, omega, tau, t_reg, MAX_SIM_TIME);
    if ~ok, failCnt = failCnt+1; else, failCnt = 0; end
    if failCnt > MAX_CONSEC_FAILS, J = 1e6; return; end
    pause(PAUSE_BETWEEN_SIMS);
end

bad = isnan(vSim);
if sum(~bad) < 2, J = 1e6; return; end
if any(bad)
    vSim(bad) = interp1(f_opt(~bad), vSim(~bad), f_opt(bad), 'linear', 'extrap');
end

err = vSim - v_exp_opt(:);
J   = sqrt(sum(w_opt(:) .* err.^2) / sum(w_opt));

if J < bestJ
    rmse_raw = sqrt(mean(err.^2, 'omitnan'));
    fprintf('[%s] Stage %d Eval %3d | *** NEW BEST *** wRMSE=%.3f RMSE_raw=%.2f\n', ...
            fmt_time(toc(tStart)), stage, evalCount, J, rmse_raw);
end
end


%% ====================== FINAL SWEEP & PLOT ======================
function do_final_sweep_and_plot(model,C0,F_ALL,f_exp,v_exp,t_reg,MAX_SIM_TIME,...
                                  th1,th2,th3,th4,th5,th6)
fprintf('\n========== FINAL SWEEP v13 (11 frequenze) ==========\n');

% Costruisci mu_params dal best disponibile (stage6 > stage5 > stage4)
if ~isempty(th6)
    mu_s_x_fwd = th6(1); mu_c_x_fwd = th6(8);
    mu_s_y     = th6(2); mu_c_y     = th6(3);
    alpha_f    = th6(4); beta_f     = th6(5);
    dkv_f      = th6(6); dvisc_f    = th6(7);
    mu_s_x_bwd = th1(3); mu_c_x_bwd = th1(4);
    mu_s_rot   = th1(5); mu_c_rot   = th1(6);
    fprintf('[Final] Usando best Stage 6\n');
elseif ~isempty(th5)
    mu_s_x_fwd = th1(1); mu_c_x_fwd = th1(2);
    mu_s_x_bwd = th1(3); mu_c_x_bwd = th1(4);
    mu_s_rot   = th1(5); mu_c_rot   = th1(6);
    mu_s_y     = th5(5); mu_c_y     = th2(2);
    alpha_f    = th5(2); beta_f     = th5(3);
    dkv_f      = th5(4); dvisc_f    = th5(1);
    fprintf('[Final] Usando best Stage 5\n');
else
    mu_s_x_fwd = th1(1); mu_c_x_fwd = th1(2);
    mu_s_x_bwd = th1(3); mu_c_x_bwd = th1(4);
    mu_s_rot   = th1(5); mu_c_rot   = th1(6);
    mu_s_y     = th2(1); mu_c_y     = th2(2);
    alpha_f    = th4(1); beta_f     = th4(2);
    dkv_f      = th4(3); dvisc_f    = th3;
    fprintf('[Final] Usando best Stage 4\n');
end

mu = [mu_s_x_fwd; mu_c_x_fwd; mu_s_x_bwd; mu_c_x_bwd;
      mu_s_y; mu_c_y; mu_s_rot; mu_c_rot; alpha_f; beta_f; dvisc_f];

fprintf('\n[Final] Parametri usati:\n');
fprintf('  mu_s_x_fwd=%.4f  mu_c_x_fwd=%.6f\n', mu(1),  mu(2));
fprintf('  mu_s_x_bwd=%.4f  mu_c_x_bwd=%.6f\n', mu(3),  mu(4));
fprintf('  mu_s_y=%.4f       mu_c_y=%.5f\n',     mu(5),  mu(6));
fprintf('  mu_s_rot=%.5f    mu_c_rot=%.6f\n',    mu(7),  mu(8));
fprintf('  alpha=%.1f  beta=%.3f  dKV=%.5f  dVisc=%.5f\n', ...
        alpha_f, beta_f, dkv_f, dvisc_f);

assignin('base','mu_params', mu);
assignin('base','d_KV_base', dkv_f);
C_eff = C0; assignin('base','C', C_eff);

vSim = nan(numel(F_ALL),1);
for k = 1:numel(F_ALL)
    omega = 2*pi*F_ALL(k); tau = 1/(2.5*omega);
    [vSim(k), ok] = robust_sim(model, omega, tau, t_reg, MAX_SIM_TIME);
    fprintf(' f=%5.1f Hz   vSim=%7.2f mm/s  [%s]\n', F_ALL(k), vSim(k), ok_str(ok));
end

vExpAll = interp1(f_exp, v_exp, F_ALL(:), 'linear', 'extrap');
RMSE    = sqrt(mean((vSim - vExpAll).^2, 'omitnan'));
fprintf('\nRMSE finale (11 frequenze): %.3f mm/s\n', RMSE);

plot_comparison(F_ALL, vSim, f_exp, v_exp, RMSE);
print_error_table(F_ALL, vSim, vExpAll, RMSE);

outdir = '.fig';
if ~exist(outdir,'dir'), mkdir(outdir); end
saveas(gcf, fullfile(outdir,'exp_vs_results_6dof_v13.fig'));
saveas(gcf, fullfile(outdir,'exp_vs_results_6dof_v13.png'));
fprintf('Figure salvate in: %s\n', outdir);
end


%% ====================== FUNZIONI AUSILIARIE ======================
function [vMean, ok] = robust_sim(model, omega, tau, t_reg, MAX_SIM_TIME)
ok = true; vMean = NaN;
assignin('base','omega', omega); assignin('base','tau', tau);
for attempt = 1:3
    try
        ticSim = tic; S = sim(model);
        if toc(ticSim) > MAX_SIM_TIME, error('timeout'); end
        t  = S.q.time(:);
        q  = squeeze(S.q.signals.values);
        dt = mean(diff(t));
        v1 = [0; diff(q(1,:)')/dt];
        v2 = [0; diff(q(4,:)')/dt];
        idx   = t >= t_reg;
        vMean = 1e3 * mean(0.5*(v1(idx) + v2(idx)));
        return;
    catch ME
        warning('[robust_sim] attempt %d/3 failed at f=%.1f Hz: %s', ...
                attempt, omega/(2*pi), ME.message);
        ok = false;
        try set_param(model,'SimulationCommand','update'); catch, end
        if attempt < 3
            try
                bdclose(model); load_system(model);
                set_param(model,'FastRestart','on');
            catch, end
        end
    end
end
end

function plot_comparison(F_ALL, vSim, f_exp, v_exp, RMSE)
colSim  = [0  0.45 0.74];
colExp  = [0.85 0.33 0.10];
colLine = [0.4 0.4 0.4];
yMax = max([vSim(:); v_exp(:)], [], 'omitnan') * 1.12;

figure('Name','Experiments vs Simulation v13','Color','w','Position',[100 80 950 640]);
hold on; grid on; box on;
plot(F_ALL, vSim,'--','Color',colLine,'LineWidth',1.6,'DisplayName','Sim trend');
scatter(F_ALL, vSim, 110, colSim,'filled','o','MarkerEdgeColor','k','LineWidth',1.2,'DisplayName','Simulation v13');
scatter(f_exp, v_exp, 130, colExp,'filled','s','MarkerEdgeColor','k','LineWidth',1.2,'DisplayName','Experiments');
ylim([0 yMax]);
xlabel('Frequency [Hz]','FontSize',13,'FontWeight','bold');
ylabel('Average Speed [mm/s]','FontSize',13,'FontWeight','bold');
title(sprintf('Experiments vs Simulation v13 | RMSE = %.2f mm/s', RMSE),'FontSize',16,'FontWeight','bold');
legend('Location','best','FontSize',11);
hold off;
end

function print_error_table(F_ALL, vSim, vExpAll, RMSE)
fprintf('\n====== PER-FREQUENCY ERROR TABLE (v13) ======\n');
fprintf('%-7s %10s %10s %12s\n','f[Hz]','vExp','vSim','err[mm/s]');
fprintf('%s\n', repmat('-',1,50));
for k = 1:numel(F_ALL)
    marker = '';
    if abs(vSim(k)-vExpAll(k)) > 15, marker = ' <<'; end
    fprintf('%-7.1f %10.2f %10.2f %12.2f%s\n', ...
            F_ALL(k), vExpAll(k), vSim(k), vSim(k)-vExpAll(k), marker);
end
fprintf('%s\n', repmat('-',1,50));
fprintf('%-7s %10s %10s %12.2f <- RMSE(11f)\n','RMSE','','',RMSE);
end

function [f_exp, v_exp] = load_exp_xy(figPath)
fprintf('[data] Loading experimental data: %s\n', figPath);
fig = openfig(figPath,'invisible');
ax  = gca;
s   = findall(ax,'Type','scatter');
l   = findall(ax,'Type','line');
if ~isempty(s)
    f_exp = s(1).XData(:); v_exp = s(1).YData(:);
elseif ~isempty(l)
    f_exp = l(1).XData(:); v_exp = l(1).YData(:);
else
    close(fig); error('No data found in figure');
end
close(fig);
end

function ensure_model_loaded(model, Tsim)
try
    if ~bdIsLoaded(model), load_system(model); end
    set_param(model,'StopTime',num2str(Tsim),'Solver','ode15s',...
              'RelTol','1e-2','AbsTol','1e-3','MaxStep','0.001','FastRestart','on');
catch
    bdclose('all'); load_system(model);
    set_param(model,'FastRestart','on','StopTime',num2str(Tsim));
end
end

function [t1,t2,t3,t4,t5,t6] = load_all_checkpoints(ck,s1,s2,s3,s4,s5,s6)
if exist(ck.s1,'file'), L=load(ck.s1); t1=L.theta_s1; else, t1=s1; end
if exist(ck.s2,'file'), L=load(ck.s2); t2=L.theta_s2; else, t2=s2; end
if exist(ck.s3,'file'), L=load(ck.s3); t3=L.theta_s3; else, t3=s3; end
if exist(ck.s4,'file'), L=load(ck.s4); t4=L.theta_s4; else, t4=s4; end
if exist(ck.s5,'file'), L=load(ck.s5); t5=L.theta_s5; else, t5=s5; end
if exist(ck.s6,'file'), L=load(ck.s6); t6=L.theta_s6; else, t6=s6; end
end

function copy_checkpoint_if_needed(src, dst, varname)
% Copia un checkpoint da v12 a v13 se dst non esiste ancora
if exist(src,'file') && ~exist(dst,'file')
    try
        L = load(src);
        if isfield(L, varname)
            eval([varname ' = L.' varname ';']);
            save(dst, varname, '-v7.3');
            fprintf('[checkpoint] Copiato %s -> %s\n', src, dst);
        end
    catch ME
        fprintf('[checkpoint] Impossibile copiare %s: %s\n', src, ME.message);
    end
end
end

function s = ok_str(ok)
if ok, s='OK'; else, s='FAIL'; end
end

function s = fmt_time(t)
if t < 60
    s = sprintf('%.0fs', t);
elseif t < 3600
    s = sprintf('%dm%02ds', floor(t/60), round(mod(t,60)));
else
    s = sprintf('%dh%02dm', floor(t/3600), floor(mod(t/60,60)));
end
end