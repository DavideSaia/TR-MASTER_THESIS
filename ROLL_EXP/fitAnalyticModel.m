function results = fitAnalyticModel(meanCycle, analyticForceFunc, C0)
% fitAnalyticModel - Fit ai minimi quadrati del modello analitico
%
% Input:
%   meanCycle          : struct output di computeMeanHysteresis
%   analyticForceFunc  : function handle f = func(l_d, C)
%                        dove l_d è il displacement scalare
%                        e C è la matrice 3×1 dei parametri
%   C0      : vettore 3×1 di condizioni iniziali per i parametri
%
% Output:
%   results.x_disp     : vettore N×1 dei displacement
%   results.b          : vettore N×1 delle forze sperimentali
%   results.C          : vettore 3×1 dei parametri ottimali (minimi quadrati)
%   results.f_analytic : vettore N×1 delle forze analitiche
%   results.error      : vettore N×1 degli errori (sperimentale - analitico)
%   results.rmse       : Root Mean Square Error
%   results.r_squared  : Coefficiente di determinazione R²

%% 1. Estrai i displacement e le forze dal ciclo medio
x_disp = meanCycle.x(:);
b = meanCycle.f(:);
N = numel(x_disp);

%% 2. Controllo input iniziale
if nargin < 3 || isempty(C0)
    C0 = zeros(3,1);
end

%% 3. Definizione della funzione obiettivo (residui)
% La funzione calcola i residui tra forze sperimentali e analitiche
objectiveFun = @(C) computeResiduals(C, x_disp, b, analyticForceFunc);

%% 4. Vincoli (opzionali)
lb = [1e3;1e3; 1e3];
ub = [1e6; 1e6; 1e6];

%% 5. Risoluzione con lsqnonlin (nonlinear least squares)
opts = optimoptions('lsqnonlin', ...
    'Display', 'iter', ...
    'MaxIterations', 1000, ...
    'MaxFunctionEvaluations', 3000, ...
    'FunctionTolerance', 1e-10, ...
    'StepTolerance', 1e-10);

C_opt = lsqnonlin(objectiveFun, C0, lb, ub, opts);

%% 6. Calcola le forze analitiche con i parametri ottimali
f_analytic = zeros(N, 1);
for i = 1:N
    f_analytic(i) = analyticForceFunc(x_disp(i), C_opt);
end

%% 7. Calcola gli errori e metriche
error = b - f_analytic;
rmse = sqrt(mean(error.^2));
ss_res = sum(error.^2);
ss_tot = sum((b - mean(b)).^2);
r_squared = 1 - (ss_res / ss_tot);

%% 8. Salva risultati
results.x_disp = x_disp;
results.b = b;
results.C = C_opt;
results.f_analytic = f_analytic;
results.error = error;
results.rmse = rmse;
results.r_squared = r_squared;

%% 9. Stampa risultati
fprintf('\n=== RISULTATI FIT ANALITICO (lsqnonlin) ===\n')
fprintf('Parametri identificati (matrice C):\n')
fprintf('  C(1) = %.6e\n', C_opt(1))
fprintf('  C(2) = %.6e\n', C_opt(2))
fprintf('  C(3) = %.6e\n', C_opt(3))
fprintf('\nQualità del fit:\n')
fprintf('  RMSE = %.6e\n', rmse)
fprintf('  R² = %.6f\n', r_squared)

%% 10. Plot di confronto
figure;
subplot(2,1,1)
hold on
plot(x_disp, b, 'b-', 'LineWidth', 2)
plot(x_disp, f_analytic, 'r--', 'LineWidth', 2)
xlabel('Displacement')
ylabel('Force')
title('Confronto: Sperimentale vs Analitico (curva media)')
legend('Sperimentale','Analitico')
grid on

subplot(2,1,2)
plot(x_disp, error, 'k-')
hold on
plot(x_disp, zeros(N,1),'r--')
xlabel('Displacement')
ylabel('Errore')
title(sprintf('Errore: RMSE=%.4e, R²=%.4f',rmse, r_squared))
grid on

end

%% Funzione ausiliaria per calcolare i residui
function residuals = computeResiduals(C, x_disp, b, analyticForceFunc)
    % Calcola i residui per ogni punto di displacement
    N = length(x_disp);
    residuals = zeros(N, 1);
    
    for i = 1:N
        f_model = analyticForceFunc(x_disp(i), C);
        residuals(i) = b(i) - f_model;
    end
end