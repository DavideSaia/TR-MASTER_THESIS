function plot_tensegrity_robot(p, d, c)

figure;
hold on;
axis equal;
grid on;
xlabel('x [m]');
ylabel('y [m]');
title('Tensegrity Robot - Kinematic Configuration');

%% ---- CORPO 1 (punti p) ----
% Connessioni: p1->p2, p1->p3, p2->p4, p3->p5
connections_p = [1 2; 1 3; 2 4; 3 5];

for i = 1:size(connections_p, 1)
    idx_a = connections_p(i, 1);
    idx_b = connections_p(i, 2);
    plot([p(1, idx_a), p(1, idx_b)], [p(2, idx_a), p(2, idx_b)], ...
        'b-', 'LineWidth', 1.5);
end

% Plot punti p con etichette
plot(p(1,:), p(2,:), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
for i = 1:5
    text(p(1,i), p(2,i), sprintf('  p%d', i), 'Color', 'b', 'FontSize', 10);
end

% Plot centro c1
plot(c(1,1), c(2,1), 'bs', 'MarkerSize', 10, 'MarkerFaceColor', 'cyan');
text(c(1,1), c(2,1), '  c1', 'Color', 'b', 'FontSize', 10);

%% ---- CORPO 2 (punti d) ----
% Connessioni: d1->d2, d1->d3, d1->d4, d1->d5
connections_d = [1 2; 1 3; 1 4; 1 5];

for i = 1:size(connections_d, 1)
    idx_a = connections_d(i, 1);
    idx_b = connections_d(i, 2);
    plot([d(1, idx_a), d(1, idx_b)], [d(2, idx_a), d(2, idx_b)], ...
        'r-', 'LineWidth', 1.5);
end

% Plot punti d con etichette
plot(d(1,:), d(2,:), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
for i = 1:5
    text(d(1,i), d(2,i), sprintf('  d%d', i), 'Color', 'r', 'FontSize', 10);
end

% Plot centro c2
plot(c(1,2), c(2,2), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'yellow');
text(c(1,2), c(2,2), '  c2', 'Color', 'r', 'FontSize', 10);

hold off;
end