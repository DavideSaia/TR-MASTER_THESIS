function out = processSingleHysteresisCycle( ...
    X, F, nCycle, Npts, doPlot)

% --------------------------------------------------
% x, f      : vettori ciclixN sample
% Npts      : punti rappresentativi per ramo
% doPlot    : true / false
% --------------------------------------------------

out = struct();

[nC, nSamples] = size(X);
assert(nC == nCycle, 'Dimensione X incoerente con nCycle');

mid = floor(nSamples/2);

%% Calcola limiti globali per gli assi
x_all = X(:);
f_all = F(:);
x_lim = [min(x_all) max(x_all)];
f_lim = [min(f_all) max(f_all)];
x_range = x_lim(2) - x_lim(1);
f_range = f_lim(2) - f_lim(1);
x_lim = x_lim + [-0.05 0.05] * x_range;
f_lim = f_lim + [-0.05 0.05] * f_range;

for k = 1:nCycle
    
    x = X(k, :).';
    f = F(k, :).';
    
    %% 1. Split carico / scarico
    xL_raw = x(1:mid);        fL_raw = f(1:mid);
    xU_raw = x(mid+1:end);    fU_raw = f(mid+1:end);
    
    %% 2. Pulizia dal rumore
    xL = sgolayfilt(xL_raw, 3, 11);
    fL = sgolayfilt(fL_raw, 3, 11);
    
    xU = sgolayfilt(xU_raw, 3, 11);
    fU = sgolayfilt(fU_raw, 3, 11);
    
    %% 3. CARICO: ordine crescente
    [xL, iL] = sort(xL);   
    fL = fL(iL);
    [xL, iL] = unique(xL, 'stable');   
    fL = fL(iL);
    
    %% 4. SCARICO: ordine DECRESCENTE
    [xU, iU] = sort(xU, 'descend');   
    fU = fU(iU);
    [xU, iU] = unique(xU, 'stable');   
    fU = fU(iU);
    
    %% 5. Range comune per interpolazione
    x_min = max(min(xL), min(xU));
    x_max = min(max(xL), max(xU));
    
    %% 6. Griglia uniforme
    xL_i = linspace(x_min, x_max, Npts);
    xU_i = linspace(x_max, x_min, Npts);
    
    %% 7. Interpolazione
    fL_i = interp1(xL, fL, xL_i, 'pchip');
    fU_i = interp1(xU, fU, xU_i, 'pchip');
    
    %% 8. Salvataggio
    out(k).xL = xL_i;
    out(k).xU = xU_i;
    out(k).fL = fL_i;
    out(k).fU = fU_i;
    
    out(k).x_cycle = [xL_i xU_i];
    out(k).f_cycle = [fL_i fU_i];
    
    %% 9. Plot ciclo completo
    if doPlot
        figure; hold on; box on; grid on
        plot(x, f, '.', 'Color', [0.8 0.8 0.8])
        plot(xL_i, fL_i, 'b', 'LineWidth', 2)
        plot(xU_i, fU_i, 'r', 'LineWidth', 2)
        xlim(x_lim)
        ylim(f_lim)
        xlabel('Displacement')
        ylabel('Force')
        title(sprintf('Ciclo %d', k))
        legend('Dati grezzi', 'Carico', 'Scarico', 'Location', 'best')
        set(gca, 'FontSize', 12)
    end
end

%% 10. Displacement comune globale
out(1).x_common = [xL_i xU_i];

end