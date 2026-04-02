%% DE CHARACTERIZATION SCRIPT
clc, clear all, close all
%%
DE_P.L1   = 23.5e-3;
DE_P.L2   = 77.7e-3;
DE_P.L3   = 0.05e-3;
DE_P.beta = 2.46e-8;
%% load experiment
freq      = 0.1;
cycle     = 6;
exp_title = ".exp/0p1_LV_17mm_6cycles.tdms";
tmp       = tdmsread(exp_title);
data      = tmp{1};
%Extract field 
raw_time  = double(data.Timestamp);
raw_force = double(data.Force);
raw_displ = double(data.("Motor position"));
%index experiment 
indstart  = 2;
indend    = find(raw_time == (1/freq)*cycle*1e+6 + 1);
%force & stretch 
force     = -raw_force(indstart : indend);
displ     = -raw_displ(indstart : indend);
force     = force - force(1);
displ     = displ - displ(1);
stretch   = (DE_P.L1 + displ*1e-3)/DE_P.L1;
[stretchpercycle, forcepercycle] = divide_in_cycle(DE_P.L1*stretch, force, cycle);

%% ============== SAMPLING FORCE & DISPLACEMENT ===========
% Element per Cycle
n_element = length(stretchpercycle);

%compute the interpolation & plot sample per cycle 
cycle_hist = processSingleHysteresisCycle(stretchpercycle,forcepercycle,cycle,n_element/4,true);  
cycle_mean = computeMeanHysteresis(cycle_hist);


%% ========== COMPUTE DE FORCE ==================
syms l_DE C1 C2 C3 
C = [C1;C2;C3]; %[3x1]
F_DE_sym = compute_force_de(l_DE,C);
%define matlabFunc
F_DE = matlabFunction(F_DE_sym, 'Vars',{l_DE,C});
%compute the fit & plot 
% C0 = [19;-2.5;1.5]*1e4; %initial condition 
C0 = [19;-2.5;1.5]*1e4;
%C0 = [3.8043 ;   0.8416  ; -0.5170]*1e5; %article params
F_DE_analityc = fitAnalyticModel(cycle_mean,F_DE,C0);

% Displacement common 
x_disp = cycle_mean.x(:);
%Optimal parameter
% C_opt = [3.8043;0.8416;-0.5170]*1e5;
C_opt = [19;0.1;0.128]*1e4;
%index point 
N = numel(x_disp);

for i = 1:N
    f_analytic(i) = F_DE(x_disp(i), C_opt);
end
% % Plot di confronto
% figure;
% subplot(2,1,1)
% hold on
% plot(x_disp, cycle_mean.f(:), 'b-', 'LineWidth', 2)
% plot(x_disp, f_analytic, 'r--', 'LineWidth', 2)
% xlabel('Displacement')
% ylabel('Force')
% title('Confronto: Sperimentale vs Analitico (curva media)')
% legend('Sperimentale','Analitico')
% grid on
% Plot di confronto
figure;
subplot(2,1,1)
hold on
plot(x_disp./DE_P.L1, cycle_mean.f(:), 'b-', 'LineWidth', 2)
plot(x_disp./DE_P.L1, f_analytic, 'r--', 'LineWidth', 2)
xlabel('Stretch')
ylabel('Force')
title('Confronto: Sperimentale vs Analitico (curva media)')
legend('Sperimentale','Analitico',Location='bestoutside')
grid on

%% ===============COMPARISON WITH APPROXIMATED C PARAMETERS ============
%Curve with simulated parameters 
% C_sim = [19;-2.5;1.5]*1e4; %experimental values Gio
% C_sim = [19.45;0.1;0.12]*1e4; %experimental values 0.1 Hz
C_sim = [19.45+(19.45*0.75);0.1+(0.1*0.75);0.12+(0.12*0.75)]*1e4; %experimental values 0.1 Hz + 10%
% C_sim = [3.8;0.42;-0.52]*1e5;
%index point 
N = numel(x_disp);

for i = 1:N
    f_analytic_exp(i) = F_DE(x_disp(i), C_sim);
end
% Plot di confronto
figure;
subplot(2,1,1)
hold on
ylim([-2 10])
plot(x_disp, cycle_mean.f(:), 'b-', 'LineWidth', 2)
plot(x_disp, f_analytic_exp, 'r--', 'LineWidth', 2)
xlabel('Displacement [mm]')
ylabel('Force [N]')
title('Confronto: Sperimentale vs Analitico (C identificati)')
legend('Sperimentale','Analitico')
grid on