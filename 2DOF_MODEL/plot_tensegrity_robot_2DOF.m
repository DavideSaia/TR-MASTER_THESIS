function plot_tensegrity_robot_2DOF(p, d, c)

x1 = c(1,1);
x2 = c(1,2);

%% ---- CALCOLO LIMITI ASSI CON MARGINE ----
all_x = [p(1,:), d(1,:), c(1,:)];
all_y = [p(2,:), d(2,:), c(2,:)];
margin_x = 0.015;
margin_y = 0.015;
x_min = min(all_x) - margin_x;
x_max = max(all_x) + margin_x;
y_min = min(all_y) - margin_y;
y_max = max(all_y) + margin_y;

cx_mid     = (x_min + x_max) / 2;
cy_mid     = (y_min + y_max) / 2;
half_range = max((x_max - x_min), (y_max - y_min)) / 2;

figure('Position', [100 100 900 700]);
hold on;
axis equal;
grid on;
grid minor;
box on;
xlabel('x [m]', 'FontSize', 12);
ylabel('y [m]', 'FontSize', 12);
title(sprintf('Tensegrity Robot — x1 = %.1f mm,  x2 = %.1f mm', ...
      x1*1e3, x2*1e3), 'FontSize', 13);

xlim([cx_mid - half_range - margin_x,  cx_mid + half_range + margin_x]);
ylim([cy_mid - half_range - margin_y,  cy_mid + half_range + margin_y]);

%% ---- helper: offset etichetta radiale rispetto al centro del corpo ----
label_offset = 0.005;
    function [ox, oy] = get_offset(px, py, cx, cy)
        dx = px - cx;
        dy = py - cy;
        n  = max(sqrt(dx^2 + dy^2), 1e-9);
        ox = label_offset * dx / n;
        oy = label_offset * dy / n;
    end

%% ---- CONNESSIONI DEA TRA I DUE CORPI ----
% Coppie: p2-d2, p3-d3, p4-d4, p5-d5
% (verificare con spring_displacement_2DOF)
spring_pairs  = [2 2; 3 3; 4 4; 5 5];
spring_labels = {'DE1','DE2','DE3','DE4'};
spring_colors = {[0.9 0.50 0.0];
                 [0.8 0.00 0.8];
                 [0.0 0.60 0.8];
                 [0.0 0.70 0.0]};

for k = 1:size(spring_pairs,1)
    ip  = spring_pairs(k,1);
    id_ = spring_pairs(k,2);
    px  = [p(1,ip), d(1,id_)];
    py  = [p(2,ip), d(2,id_)];
    l   = norm([px(2)-px(1), py(2)-py(1)]);
    col = spring_colors{k};
    plot(px, py, '--', 'Color', col, 'LineWidth', 1.8);
    % etichetta perpendicolare al segmento, lato superiore
    dx_s = px(2)-px(1);
    dy_s = py(2)-py(1);
    ns   = max(sqrt(dx_s^2+dy_s^2), 1e-9);
    perp_x = -dy_s/ns * 0.004;
    perp_y =  dx_s/ns * 0.004;
    text(mean(px)+perp_x, mean(py)+perp_y, ...
         sprintf('%s %.1f mm', spring_labels{k}, l*1e3), ...
         'Color', col, 'FontSize', 7.5, ...
         'HorizontalAlignment', 'center');
end

%% ---- CORPO 1 — FRONT (blu) ----
% Connessioni originali corrette: p1->p2, p1->p3, p2->p4, p3->p5
connections_p = [1 2;
                 1 3;
                 2 4;
                 3 5];

for i = 1:size(connections_p,1)
    ia = connections_p(i,1);
    ib = connections_p(i,2);
    plot([p(1,ia), p(1,ib)], [p(2,ia), p(2,ib)], ...
         'b-', 'LineWidth', 2.5);
end

% Nodi body 1
plot(p(1,:), p(2,:), 'bo', ...
     'MarkerSize', 8, 'MarkerFaceColor', 'b', 'LineWidth', 1.5);

% Etichette offset radiale da c1
for i = 1:5
    [ox, oy] = get_offset(p(1,i), p(2,i), c(1,1), c(2,1));
    text(p(1,i)+ox, p(2,i)+oy, sprintf('p%d',i), ...
         'Color', 'b', 'FontSize', 9, 'FontWeight', 'bold', ...
         'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'middle');
end

% Centro c1
plot(c(1,1), c(2,1), 's', 'MarkerSize', 12, ...
     'MarkerFaceColor', 'cyan', 'MarkerEdgeColor', 'b', 'LineWidth', 1.5);
text(c(1,1)+0.003, c(2,1)-0.006, ...
     sprintf('c1 (front)  x_1=%.1f mm', x1*1e3), ...
     'Color', 'b', 'FontSize', 8, 'FontWeight', 'bold');

%% ---- CORPO 2 — REAR (rosso) ----
% Connessioni originali corrette: d1->d2, d1->d3, d1->d4, d1->d5
connections_d = [1 2;
                 1 3;
                 1 4;
                 1 5];

for i = 1:size(connections_d,1)
    ia = connections_d(i,1);
    ib = connections_d(i,2);
    plot([d(1,ia), d(1,ib)], [d(2,ia), d(2,ib)], ...
         'r-', 'LineWidth', 2.5);
end

% Nodi body 2
plot(d(1,:), d(2,:), 'ro', ...
     'MarkerSize', 8, 'MarkerFaceColor', 'r', 'LineWidth', 1.5);

% Etichette offset radiale da c2
for i = 1:5
    [ox, oy] = get_offset(d(1,i), d(2,i), c(1,2), c(2,2));
    text(d(1,i)+ox, d(2,i)+oy, sprintf('d%d',i), ...
         'Color', 'r', 'FontSize', 9, 'FontWeight', 'bold', ...
         'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'middle');
end

% Centro c2
plot(c(1,2), c(2,2), 's', 'MarkerSize', 12, ...
     'MarkerFaceColor', 'yellow', 'MarkerEdgeColor', 'r', 'LineWidth', 1.5);
text(c(1,2)-0.003, c(2,2)-0.006, ...
     sprintf('c2 (rear)  x_2=%.1f mm', x2*1e3), ...
     'Color', 'r', 'FontSize', 8, 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'right');

%% ---- LEGENDA ----
h(1) = plot(nan, nan, 'b-', 'LineWidth', 2.5);
h(2) = plot(nan, nan, 'r-', 'LineWidth', 2.5);
h(3) = plot(nan, nan, '--', 'Color', [0.9 0.5 0.0], 'LineWidth', 1.8);
legend(h, 'Body 1 (front)', 'Body 2 (rear)', 'DEA springs', ...
       'Location', 'northeast', 'FontSize', 10);

hold off;
end