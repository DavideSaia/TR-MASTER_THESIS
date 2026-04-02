% ROBOT ANIMATION - INTERACTIVE VERSION (FIXED AXES)
% =================================================

% === TEMPO MASSIMO DI SIMULAZIONE ===
% Imposta qui il tempo minimo e massimo da animare (in secondi).
% Usa inf (o 0) per t_min_anim per partire dall'inizio.
% Usa inf per t_max_anim per animare l'intera simulazione.
t_min_anim = 0;
t_max_anim = inf;

% === GLOBAL VARIABLES FOR ANIMATION CONTROL ===
global anim_paused anim_stop anim_restart anim_speed_factor
anim_paused = false;
anim_stop = false;
anim_restart = false;
anim_speed_factor = 0.1;

% === LOAD DATA FROM WORKSPACE ===
t = out.coms.time;
c = out.coms.signals;
c1 = squeeze(c.values(:,1,:));
c2 = squeeze(c.values(:,2,:));
p = out.p_body.signals;
p1 = squeeze(p.values(:,1,:)); p2 = squeeze(p.values(:,2,:));
p3 = squeeze(p.values(:,3,:)); p4 = squeeze(p.values(:,4,:));
p5 = squeeze(p.values(:,5,:));
d = out.d_body.signals;
d1 = squeeze(d.values(:,1,:)); d2 = squeeze(d.values(:,2,:));
d3 = squeeze(d.values(:,3,:)); d4 = squeeze(d.values(:,4,:));
d5 = squeeze(d.values(:,5,:));
q = double(out.q.signals.values);

% === LIMITAZIONE AL TEMPO MINIMO ===
if isinf(t_min_anim) || t_min_anim <= 0
    i_min = 1;
else
    i_min = find(t >= t_min_anim, 1, 'first');
    if isempty(i_min)
        error('t_min_anim (%.2f s) is greater than the last time sample (%.2f s).', ...
            t_min_anim, t(end));
    end
end

% === LIMITAZIONE AL TEMPO MASSIMO ===
if isinf(t_max_anim)
    i_max = length(t);
else
    i_max = find(t <= t_max_anim, 1, 'last');
    if isempty(i_max)
        error('t_max_anim (%.2f s) is smaller than the first time sample (%.2f s).', ...
            t_max_anim, t(1));
    end
end

if i_min > i_max
    error('t_min_anim (%.2f s) must be smaller than t_max_anim (%.2f s).', ...
        t_min_anim, t_max_anim);
end

% Tronca tutti i vettori temporali alla finestra [t_min_anim, t_max_anim]
t   = t(i_min:i_max);
c1  = c1(:, i_min:i_max);  c2  = c2(:, i_min:i_max);
p1  = p1(:, i_min:i_max);  p2  = p2(:, i_min:i_max);
p3  = p3(:, i_min:i_max);  p4  = p4(:, i_min:i_max);  p5  = p5(:, i_min:i_max);
d1  = d1(:, i_min:i_max);  d2  = d2(:, i_min:i_max);
d3  = d3(:, i_min:i_max);  d4  = d4(:, i_min:i_max);  d5  = d5(:, i_min:i_max);
q   = q(:, i_min:i_max);

fprintf('Animazione limitata a t = [%.2f s, %.2f s] (campioni: %d / %d)\n', ...
    t(1), t(end), i_max - i_min + 1, length(out.coms.time));

% === GET SIMULATION FREQUENCY FROM WORKSPACE ===
if ~exist('omega', 'var')
    error('Variable "omega" not found in workspace. Please define the simulation frequency.');
end
% sim_frequency = omega/(2*pi);
sim_frequency = omega_n(k)/(2*pi);

% === ANIMATION PARAMETERS ===
speed_factor = anim_speed_factor;
skip_frames = 1;
min_dt = 0.02;

% === COMPLETE TRAJECTORY ===
com_traj_x = mean([c1(1,:); c2(1,:)]);
com_traj_y = mean([c1(2,:); c2(2,:)]);

all_points_x = [p1(1,:) p2(1,:) p3(1,:) p4(1,:) p5(1,:) d1(1,:) d2(1,:) d3(1,:) d4(1,:) d5(1,:)];
all_points_y = [p1(2,:) p2(2,:) p3(2,:) p4(2,:) p5(2,:) d1(2,:) d2(2,:) d3(2,:) d4(2,:) d5(2,:)];

min_x = min(all_points_x); max_x = max(all_points_x);
min_y = min(all_points_y); max_y = max(all_points_y);
range_x = max_x - min_x;
range_y = max_y - min_y;
motion_ratio = range_x / range_y;
center_x = (min_x + max_x) / 2;
center_y = (min_y + max_y) / 2;

robot_pts_x_init = [p1(1,1) p2(1,1) p3(1,1) p4(1,1) p5(1,1) d1(1,1) d2(1,1) d3(1,1) d4(1,1) d5(1,1)];
robot_pts_y_init = [p1(2,1) p2(2,1) p3(2,1) p4(2,1) p5(2,1) d1(2,1) d2(2,1) d3(2,1) d4(2,1) d5(2,1)];
robot_width  = max(robot_pts_x_init) - min(robot_pts_x_init);
robot_height = max(robot_pts_y_init) - min(robot_pts_y_init);
typical_robot_size = max(robot_width, robot_height);

margin_moving = 0.25;
margin_stationary = 0.15;
if motion_ratio > 2.5
    half_width_x = range_x / 2 * (1 + margin_moving);
    half_width_y = max(range_y / 2 * (1 + margin_stationary), typical_robot_size * 1.5);
elseif motion_ratio < 0.4
    half_width_y = range_y / 2 * (1 + margin_moving);
    half_width_x = max(range_x / 2 * (1 + margin_stationary), typical_robot_size * 1.5);
else
    max_range = max(range_x, range_y);
    if max_range < 0.01, max_range = 0.1; end
    half_size = max_range / 2 * (1 + 0.25);
    half_width_x = half_size;
    half_width_y = half_size;
end

min_half_width = typical_robot_size * 1.2;
half_width_x = max(half_width_x, min_half_width);
half_width_y = max(half_width_y, min_half_width);
xlim_fixed = [center_x - half_width_x, center_x + half_width_x];
ylim_fixed = [center_y - half_width_y, center_y + half_width_y];

% === VELOCITY CALCULATIONS ===
dt_vec = diff(t);
vq1_x = [0; diff(q(1,:))' ./ dt_vec]; vq1_y = [0; diff(q(2,:))' ./ dt_vec];
vq2_x = [0; diff(q(4,:))' ./ dt_vec]; vq2_y = [0; diff(q(5,:))' ./ dt_vec];
max_v_front = max(sqrt(vq1_x.^2 + vq1_y.^2)); if max_v_front==0, max_v_front=1; end
max_v_back  = max(sqrt(vq2_x.^2 + vq2_y.^2)); if max_v_back==0,  max_v_back=1;  end
arrow_length_base = 0.12;
arrow_min_length  = 0.04;

% === FIGURE WITH CONTROL BUTTONS ===
fig = figure('Position',[100 100 1400 800],'Color','w', ...
    'Name','Robot Animation - Interactive Controls (Fixed View)', ...
    'NumberTitle','off');

uicontrol('Style','pushbutton','String','⏸ Pause', ...
    'Position',[20 20 100 30],'Callback',@pause_animation, ...
    'FontSize',10,'BackgroundColor',[0.95 0.95 0.95]);
uicontrol('Style','pushbutton','String','▶ Resume', ...
    'Position',[130 20 100 30],'Callback',@resume_animation, ...
    'FontSize',10,'BackgroundColor',[0.95 0.95 0.95]);
uicontrol('Style','pushbutton','String','↺ Restart', ...
    'Position',[240 20 100 30],'Callback',@restart_animation, ...
    'FontSize',10,'BackgroundColor',[0.95 0.95 0.95]);
uicontrol('Style','pushbutton','String','⏹ Stop', ...
    'Position',[350 20 100 30],'Callback',@stop_animation, ...
    'FontSize',10,'BackgroundColor',[1 0.8 0.8]);

uicontrol('Style','text','String','Speed:', ...
    'Position',[470 20 60 20],'FontSize',10,'BackgroundColor',[0.9 0.9 0.9]);
speed_slider = uicontrol('Style','slider', ...
    'Position',[540 20 120 20], ...
    'Min',0.1,'Max',2,'Value',anim_speed_factor, ...
    'Callback',@change_speed,'BackgroundColor',[0.9 0.9 0.9]);
uicontrol('Style','text','String','Slow', ...
    'Position',[540 5 40 15],'FontSize',8,'BackgroundColor',[0.9 0.9 0.9]);
uicontrol('Style','text','String','Fast', ...
    'Position',[620 5 40 15],'FontSize',8,'BackgroundColor',[0.9 0.9 0.9]);
speed_display = uicontrol('Style','text', ...
    'String',sprintf('%.1fx realtime', anim_speed_factor), ...
    'Position',[670 20 100 20],'FontSize',9,'BackgroundColor',[0.9 0.9 0.9], ...
    'ForegroundColor',[0 0.5 0]);
status_text = uicontrol('Style','text','String','Status: Ready', ...
    'Position',[780 20 200 20],'FontSize',10,'BackgroundColor',[0.9 0.9 0.9], ...
    'HorizontalAlignment','left');

% === MAIN PLOT ===
ax = axes('Position',[0.08 0.15 0.85 0.75]);
hold on; grid on; axis equal;
xlabel('X [m]','FontSize',11);
ylabel('Y [m]','FontSize',11);
xlim(xlim_fixed);
ylim(ylim_fixed);

range_x_ax = xlim_fixed(2) - xlim_fixed(1);
range_y_ax = ylim_fixed(2) - ylim_fixed(1);
ax_pixel_width  = 1400 * 0.85;
ax_pixel_height = 800  * 0.75;
base_half  = typical_robot_size * 1.5;
base_range = 2 * base_half;
base_scale    = min(ax_pixel_width / base_range, ax_pixel_height / base_range);
current_scale = min(ax_pixel_width / range_x_ax, ax_pixel_height / range_y_ax);
visual_scale_factor = current_scale / base_scale;

h_traj_front_future = plot(c1(1,:), c1(2,:), 'b:', 'LineWidth', 1.2*visual_scale_factor, ...
    'DisplayName','Front body future path');
h_traj_back_future  = plot(c2(1,:), c2(2,:), 'r:', 'LineWidth', 1.2*visual_scale_factor, ...
    'DisplayName','Rear body future path');
h_traj_front_past = plot(nan, nan, 'b-', 'LineWidth', 2*visual_scale_factor, ...
    'DisplayName','Front body traveled path');
h_traj_back_past  = plot(nan, nan, 'r-', 'LineWidth', 2*visual_scale_factor, ...
    'DisplayName','Rear body traveled path');

h_front = plot(nan, nan, 'bo-', 'LineWidth', 2.5*visual_scale_factor, 'MarkerSize', 6*visual_scale_factor, ...
    'MarkerFaceColor','b','DisplayName','Front body');
h_back  = plot(nan, nan, 'ro-', 'LineWidth', 2.5*visual_scale_factor, 'MarkerSize', 6*visual_scale_factor, ...
    'MarkerFaceColor','r','DisplayName','Rear body');
h_d4 = plot(nan, nan, 'ro', 'LineWidth', 2.5*visual_scale_factor, 'MarkerSize', 6*visual_scale_factor, ...
    'MarkerFaceColor','r','HandleVisibility','off');
h_d5 = plot(nan, nan, 'ro', 'LineWidth', 2.5*visual_scale_factor, 'MarkerSize', 6*visual_scale_factor, ...
    'MarkerFaceColor','r','HandleVisibility','off');
h_conn_d4 = plot(nan, nan, 'r-', 'LineWidth', 2.5*visual_scale_factor, 'HandleVisibility','off');
h_conn_d5 = plot(nan, nan, 'r-', 'LineWidth', 2.5*visual_scale_factor, 'HandleVisibility','off');

h_spring = gobjects(4,1);
spring_names = {'Spring p2-d2','Spring p5-d5','Spring p4-d4','Spring p3-d3'};
for k = 1:4
    h_spring(k) = plot(nan, nan, 'k--', 'LineWidth', 1.5*visual_scale_factor, ...
        'DisplayName', spring_names{k});
end

h_mass = plot(nan, nan, 'bo', 'MarkerSize', 16*visual_scale_factor, 'LineWidth', 2*visual_scale_factor, ...
    'MarkerFaceColor','b','MarkerEdgeColor','b','DisplayName','Concentrated mass');

h_vel_front = quiver(nan,nan,nan,nan,'b','LineWidth',2.5*visual_scale_factor, ...
    'MaxHeadSize',1.0,'AutoScale','off','DisplayName','Front velocity');
h_vel_back  = quiver(nan,nan,nan,nan,'r','LineWidth',2.5*visual_scale_factor, ...
    'MaxHeadSize',1.0,'AutoScale','off','DisplayName','Rear velocity');

%plot(xlim_fixed,[0 0],'k--','LineWidth',1*visual_scale_factor,'HandleVisibility','off');
plot(com_traj_x(1),   com_traj_y(1),   'k.','MarkerSize',8*visual_scale_factor, ...
    'DisplayName','Start position');
plot(com_traj_x(end), com_traj_y(end), 'kx','MarkerSize',12*visual_scale_factor, ...
    'LineWidth',2*visual_scale_factor,'DisplayName','End position');
legend('Location','northeastoutside','FontSize',9);

% === LOCAL CALLBACK FUNCTIONS ===
    function pause_animation(~,~)
        global anim_paused status_text
        anim_paused = true;
        set(status_text,'String','Status: Paused');
        fprintf('Animation paused\n');
    end
    function resume_animation(~,~)
        global anim_paused status_text
        anim_paused = false;
        set(status_text,'String','Status: Running');
        fprintf('Animation resumed\n');
    end
    function restart_animation(~,~)
        global anim_restart anim_stop anim_paused status_text
        anim_restart = true;
        anim_stop    = false;
        anim_paused  = false;
        set(status_text,'String','Status: Restarting...');
        fprintf('Restarting animation...\n');
    end
    function stop_animation(~,~)
        global anim_stop anim_paused status_text
        anim_stop   = true;
        anim_paused = false;
        set(status_text,'String','Status: Stopped');
        fprintf('Animation stopped by user\n');
    end
    function change_speed(source,~)
        global anim_speed_factor speed_factor status_text speed_display
        anim_speed_factor = source.Value;
        speed_factor = anim_speed_factor;
        set(status_text,  'String', sprintf('Status: Speed %.1fx', anim_speed_factor));
        set(speed_display,'String', sprintf('%.1fx realtime',      anim_speed_factor));
        fprintf('Speed changed to %.1fx realtime\n', anim_speed_factor);
    end

% === INITIALIZATION ===
front_past_x = []; front_past_y = [];
back_past_x  = []; back_past_y  = [];
p_spring = {p2, p5, p4, p3};
d_spring = {d2, d5, d4, d3};

% === MAIN ANIMATION LOOP ===
fprintf('=== ANIMATION STARTED ===\n');
fprintf('Simulation frequency : %.2f Hz\n', sim_frequency);
fprintf('Base animation speed : %.1fx realtime\n', anim_speed_factor);
fprintf('Animation time range : %.2f -> %.2f s (of %.2f s total)\n', ...
    t(1), t(end), out.coms.time(end));
fprintf('Motion analysis      : Range X = %.4f m, Range Y = %.4f m (ratio: %.2f)\n', ...
    range_x, range_y, motion_ratio);
fprintf('\nUse buttons to control animation:\n');
fprintf(' - Pause/Resume to pause playback\n');
fprintf(' - Restart to restart from beginning\n');
fprintf(' - Stop to terminate\n');
fprintf(' - Slider to adjust playback speed\n\n');

frames = 1:skip_frames:length(t);
current_frame = 1;
animation_running = true;
tic;

while animation_running
    global anim_restart anim_stop anim_paused

    if anim_restart
        anim_restart  = false;
        current_frame = 1;
        front_past_x  = []; front_past_y = [];
        back_past_x   = []; back_past_y  = [];
        set(status_text,'String','Status: Restart complete');
        fprintf('Animation restarted\n');
    end

    for k = current_frame:length(frames)
        if anim_stop
            animation_running = false;
            break;
        end
        while anim_paused && ~anim_stop
            pause(0.1); drawnow;
        end
        if anim_stop
            animation_running = false;
            break;
        end

        i = frames(k);
        current_frame = k;

        % --- Trajectory history ---
        front_past_x = [front_past_x c1(1,i)];
        front_past_y = [front_past_y c1(2,i)];
        back_past_x  = [back_past_x  c2(1,i)];
        back_past_y  = [back_past_y  c2(2,i)];
        set(h_traj_front_past,'XData',front_past_x,'YData',front_past_y);
        set(h_traj_back_past, 'XData',back_past_x, 'YData',back_past_y);

        % --- Robot geometry ---
        set(h_front,'XData',[p4(1,i) p2(1,i) p1(1,i) p3(1,i) p5(1,i)], ...
                    'YData',[p4(2,i) p2(2,i) p1(2,i) p3(2,i) p5(2,i)]);
        set(h_back, 'XData',[d2(1,i) d1(1,i) d3(1,i)], ...
                    'YData',[d2(2,i) d1(2,i) d3(2,i)]);
        set(h_d4,'XData',d4(1,i),'YData',d4(2,i));
        set(h_d5,'XData',d5(1,i),'YData',d5(2,i));
        set(h_conn_d4,'XData',[d1(1,i) d4(1,i)],'YData',[d1(2,i) d4(2,i)]);
        set(h_conn_d5,'XData',[d1(1,i) d5(1,i)],'YData',[d1(2,i) d5(2,i)]);

        for j = 1:4
            set(h_spring(j),'XData',[p_spring{j}(1,i) d_spring{j}(1,i)], ...
                            'YData',[p_spring{j}(2,i) d_spring{j}(2,i)]);
        end
        set(h_mass,'XData',p1(1,i),'YData',p1(2,i));

        % --- Velocity arrows ---
        vf = sqrt(vq1_x(i)^2 + vq1_y(i)^2);
        vb = sqrt(vq2_x(i)^2 + vq2_y(i)^2);
        if vf > 0.01
            L = arrow_min_length + (arrow_length_base - arrow_min_length)*(vf/max_v_front);
            set(h_vel_front,'XData', p1(1,i)+0.1*vq1_x(i)/vf, ...
                            'YData', p1(2,i)+0.1*vq1_y(i)/vf, ...
                            'UData', vq1_x(i)/vf*L, 'VData', vq1_y(i)/vf*L);
        else
            set(h_vel_front,'UData',0,'VData',0);
        end
        if vb > 0.01
            L = arrow_min_length + (arrow_length_base - arrow_min_length)*(vb/max_v_back);
            set(h_vel_back,'XData', d1(1,i)+0.1*vq2_x(i)/vb, ...
                           'YData', d1(2,i)+0.1*vq2_y(i)/vb, ...
                           'UData', vq2_x(i)/vb*L, 'VData', vq2_y(i)/vb*L);
        else
            set(h_vel_back,'UData',0,'VData',0);
        end

        title(sprintf('Robot Motion Animation (Sim. freq: %.2f Hz) | t = %.2f / %.2f s (%.1f%% complete)', ...
            sim_frequency, t(i), t(end), i/length(t)*100), 'FontSize',12);
        set(status_text,'String',sprintf('Status: %.1f%% complete', i/length(t)*100));
        drawnow;

        % --- Controlled pause ---
        global anim_speed_factor
        if k < length(frames)
            next_i = frames(k+1);
            pause_duration = max((t(next_i)-t(i))/anim_speed_factor, min_dt);
            start_time = tic;
            while toc(start_time) < pause_duration && ~anim_paused && ~anim_stop && ~anim_restart
                pause(0.01);
            end
            if anim_restart, break; end
        end
    end

    if ~anim_restart && ~anim_stop
        animation_running = false;
    end
end

% === END ===
if anim_stop
    fprintf('Animation stopped by user\n');
else
    elapsed_time    = toc;
    total_sim_time  = t(end) - t(1);
    fprintf('\n=== ANIMATION COMPLETED ===\n');
    fprintf('Total animation time   : %.2f s\n', elapsed_time);
    fprintf('Simulation time shown  : %.2f s\n', total_sim_time);
    fprintf('Actual playback speed  : %.2fx realtime\n', total_sim_time/elapsed_time);
    fprintf('Simulation frequency   : %.1f Hz\n', sim_frequency);
    fprintf('\n--- FINAL POSITIONS (at t = %.2f s) ---\n', t(end));
    fprintf('Front: x=%.4f, y=%.4f, alpha=%.2f rad (%.1f deg)\n', ...
        q(1,end), q(2,end), q(3,end), rad2deg(q(3,end)));
    fprintf('Rear : x=%.4f, y=%.4f, alpha=%.2f rad (%.1f deg)\n', ...
        q(4,end), q(5,end), q(6,end), rad2deg(q(6,end)));
    if exist('x0','var')
        fprintf('\n--- DISPLACEMENTS ---\n');
        fprintf('Δx (Front): %+.4f m\n',          q(1,end)-x0(1));
        fprintf('Δy (Front): %+.4f m\n',          q(2,end)-x0(2));
        fprintf('Δalpha (Front): %+.3f rad (%+.1f deg)\n', q(3,end)-x0(3), rad2deg(q(3,end)-x0(3)));
        fprintf('Δx (Rear): %+.4f m\n',           q(4,end)-x0(4));
        fprintf('Δy (Rear): %+.4f m\n',           q(5,end)-x0(5));
        fprintf('Δalpha (Rear): %+.3f rad (%+.1f deg)\n',  q(6,end)-x0(6), rad2deg(q(6,end)-x0(6)));
    end
end

set(status_text,'String','Status: Animation complete');
fprintf('\nAnimation finished.\n');