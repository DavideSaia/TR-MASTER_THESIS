function extract_and_plot_with_nrmse(figPath)
%EXTRACT_AND_PLOT_WITH_NRMSE
%   Loads a .fig file that contains both Simulation (blue circles) 
%   and Experiments (red squares), extracts the data, computes RMSE 
%   and NRMSE (normalized by experimental range), and creates a new 
%   figure with the requested title format.
%
%   Title format: "Experiments vs Simulation - 6DOF | RMSE = XX.XX mm/s | NRMSE = XX.XX %"

if nargin < 1 || isempty(figPath)
    error('Please provide the path to the .fig file.');
end

fprintf('=== Loading .fig file: %s ===\n', figPath);

% Open the figure invisibly
fig = openfig(figPath, 'invisible');
ax  = gca;

% Find all scatter objects
scatters = findall(ax, 'Type', 'scatter');

if length(scatters) < 2
    close(fig);
    error('Could not find both simulation and experimental data points.');
end

% Identify Simulation (blue) and Experiments (red) by color
colors = zeros(length(scatters), 3);
for i = 1:length(scatters)
    colors(i,:) = scatters(i).CData(1,:);
end

% Blue has higher blue component, red has higher red component
[~, idx_blue] = max(colors(:,3));   % Simulation (blue)
idx_red = setdiff(1:length(scatters), idx_blue);

% Extract data
f_sim = scatters(idx_blue).XData(:);
v_sim = scatters(idx_blue).YData(:);

f_exp = scatters(idx_red).XData(:);
v_exp = scatters(idx_red).YData(:);

% Extract the trend line (dashed gray line) BEFORE closing the figure
lines = findall(ax, 'Type', 'line');
trend_x = [];
trend_y = [];
for i = 1:length(lines)
    if strcmp(lines(i).LineStyle, '--') && lines(i).LineWidth > 1.0
        trend_x = lines(i).XData(:);
        trend_y = lines(i).YData(:);
        break;
    end
end

close(fig);  % Close the original figure

fprintf('Extracted %d Simulation points and %d Experimental points.\n', length(f_sim), length(f_exp));

% === Compute RMSE and NRMSE ===
v_sim_interp = interp1(f_sim, v_sim, f_exp, 'linear', 'extrap');

rmse = sqrt(mean((v_sim_interp - v_exp).^2, 'omitnan'));

v_range = max(v_exp) - min(v_exp);
if v_range == 0
    nrmse_percent = 0;
else
    nrmse_percent = (rmse / v_range) * 100;
end

fprintf('RMSE  = %.2f mm/s\n', rmse);
fprintf('NRMSE = %.2f %%\n', nrmse_percent);

% === Create new figure ===
colSim  = [0 0.45 0.74];   % Blue
colExp  = [0.85 0.33 0.10]; % Red
colLine = [0.4 0.4 0.4];    % Gray trend

figure('Name', 'Experiments vs Simulation - 6DOF with NRMSE', ...
       'Color', 'w', ...
       'Position', [120 100 960 650]);

hold on; grid on; box on;

% Plot trend line if available
if ~isempty(trend_x)
    plot(trend_x, trend_y, '--', 'Color', colLine, 'LineWidth', 1.6, ...
         'DisplayName', 'Sim trend');
end

% Simulation points (blue circles)
scatter(f_sim, v_sim, 110, colSim, 'filled', 'o', ...
        'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', 'Simulation');

% Experimental points (red squares)
scatter(f_exp, v_exp, 130, colExp, 'filled', 's', ...
        'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', 'Experiments');

ylim([0, max([v_sim; v_exp]) * 1.12]);

xlabel('Frequency [Hz]', 'FontSize', 13, 'FontWeight', 'bold');
ylabel('Average Speed [mm/s]', 'FontSize', 13, 'FontWeight', 'bold');

% Requested title format
title_str = sprintf('Experiments vs Simulation - 6DOF | RMSE = %.2f mm/s | NRMSE = %.2f %%', ...
                    rmse, nrmse_percent);
title(title_str, 'FontSize', 16, 'FontWeight', 'bold');

legend('Location', 'best', 'FontSize', 11);
hold off;

% Save the new figure
outdir = '.fig';
if ~exist(outdir, 'dir')
    mkdir(outdir);
end

saveas(gcf, fullfile(outdir, 'exp_vs_results_6dof_with_nrmse.fig'));
saveas(gcf, fullfile(outdir, 'exp_vs_results_6dof_with_nrmse.png'));

fprintf('New figure created and saved successfully with NRMSE in title.\n');

end