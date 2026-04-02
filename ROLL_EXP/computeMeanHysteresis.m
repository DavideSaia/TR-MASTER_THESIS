function meanCycle = computeMeanHysteresis(cycles_data)
nCycles = numel(cycles_data);

%% Raccogli tutti i punti da tutti i cicli
all_x = [];
all_f = [];
for k = 2:nCycles
    all_x = [all_x; cycles_data(k).x_cycle(:)];
    all_f = [all_f; cycles_data(k).f_cycle(:)];
end

%% Calcola la forza media per ogni punto comune
x_common = cycles_data(1).x_common;
n_points = length(x_common);
f_mean = zeros(size(x_common));

% Per ogni punto comune, calcola la media delle forze di carico e scarico
for i = 1:n_points
    f_sum = 0;
    count = 0;
    for k = 1:nCycles
        % Trova i valori di forza corrispondenti a x_common(i) nei rami di carico e scarico
        % Interpola per ottenere il valore esatto
        if ~isempty(cycles_data(k).xL) && ~isempty(cycles_data(k).fL)
            fL_interp = interp1(cycles_data(k).xL, cycles_data(k).fL, x_common(i), 'linear', 'extrap');
            f_sum = f_sum + fL_interp;
            count = count + 1;
        end
        if ~isempty(cycles_data(k).xU) && ~isempty(cycles_data(k).fU)
            fU_interp = interp1(cycles_data(k).xU, cycles_data(k).fU, x_common(i), 'linear', 'extrap');
            f_sum = f_sum + fU_interp;
            count = count + 1;
        end
    end
    f_mean(i) = f_sum / count;
end

%% Fit lineare sulla curva media ottenuta
A = [x_common(:), ones(length(x_common), 1)];
coeffs = A \ f_mean(:);
k_mean = coeffs(1);
q_mean = coeffs(2);

%% Rigidezze individuali per rami (solo per riferimento)
kL = zeros(nCycles,1);
kU = zeros(nCycles,1);
for k = 1:nCycles
    % Fit lineare senza polyfit per i rami di carico
    AL = [cycles_data(k).xL(:), ones(length(cycles_data(k).xL), 1)];
    coeffsL = AL \ cycles_data(k).fL(:);
    kL(k) = coeffsL(1);
    
    % Fit lineare senza polyfit per i rami di scarico
    AU = [cycles_data(k).xU(:), ones(length(cycles_data(k).xU), 1)];
    coeffsU = AU \ cycles_data(k).fU(:);
    kU(k) = coeffsU(1);
end
kL_mean = mean(kL);
kU_mean = mean(kU);

%% Retta media sull'intervallo comune
% La curva f_mean è già calcolata come media punto per punto
% Qui calcoliamo anche la retta di fit per confronto (opzionale)
f_fit = k_mean * x_common + q_mean;

%% Output
meanCycle.kL = kL_mean;
meanCycle.kU = kU_mean;
meanCycle.k  = k_mean;
meanCycle.q  = q_mean;
meanCycle.x  = x_common;
meanCycle.f  = f_mean;  % Curva media punto per punto
meanCycle.f_fit = f_fit; % Retta di fit della curva media

%% Plot
figure; hold on; box on; grid on

% Calcola limiti globali
all_x_plot = [];
all_f_plot = [];
for k = 1:nCycles
    all_x_plot = [all_x_plot; cycles_data(k).x_cycle(:)];
    all_f_plot = [all_f_plot; cycles_data(k).f_cycle(:)];
end
x_lim = [min(all_x_plot) max(all_x_plot)];
f_lim = [min(all_f_plot) max(all_f_plot)];
x_range = x_lim(2) - x_lim(1);
f_range = f_lim(2) - f_lim(1);
x_lim = x_lim + [-0.05 0.05] * x_range;
f_lim = f_lim + [-0.05 0.05] * f_range;

% Plotta tutti i cicli
for k = 1:nCycles
    plot(cycles_data(k).x_cycle, cycles_data(k).f_cycle, ...
'Color',[0.8 0.8 0.8], 'LineWidth', 1)
end

% Retta media
plot(x_common, f_mean, 'm', 'LineWidth', 3)

xlim(x_lim)
ylim(f_lim)
xlabel('Displacement');
ylabel('Force')
title('Isteresi media deterministica')
legend('Cicli','Retta media', 'Location', 'best')
set(gca,'FontSize',12)

% Info sulla retta
text_str = sprintf('y = %.2f*x + %.2f', k_mean, q_mean);
text(0.05, 0.95, text_str, 'Units', 'normalized', ...
'VerticalAlignment', 'top', 'FontSize', 11, ...
'BackgroundColor', 'white', 'EdgeColor', 'black');
end