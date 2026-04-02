% ROBOT ANIMATION 2DOF - INTERACTIVE VERSION (FIXED AXES)
% =========================================================
% Adattato per il modello tensegrity_robot_CAD_2DOF
%
% Segnali disponibili dal modello:
%   out.q        -> [x1; x2]          (2x1, posizioni generalizzate)
%   out.q_dot    -> [x1p; x2p]        (2x1, velocita' generalizzate)
%   out.coms     -> [c1 c2]           (2x2, centri di massa)
%   out.p_body   -> [p1 p2 p3 p4 p5] (2x5, punti corpo anteriore)
%   out.d_body   -> [d1 d2 d3 d4 d5] (2x5, punti corpo posteriore)

% === TEMPO MASSIMO DI SIMULAZIONE ===
t_max_anim = 5;

% === STATO ANIMAZIONE (struct passata via UserData) ===
anim_state.paused       = false;
anim_state.stop         = false;
anim_state.restart      = false;
anim_state.speed_factor = 0.1;

% === LOAD DATA FROM WORKSPACE ===
t = out.coms.time;

c_vals = out.coms.signals.values;
c1 = squeeze(c_vals(:,1,:));
c2 = squeeze(c_vals(:,2,:));

p_vals = out.p_body.signals.values;
p1 = squeeze(p_vals(:,1,:));
p2 = squeeze(p_vals(:,2,:));
p3 = squeeze(p_vals(:,3,:));
p4 = squeeze(p_vals(:,4,:));
p5 = squeeze(p_vals(:,5,:));

d_vals = out.d_body.signals.values;
d1 = squeeze(d_vals(:,1,:));
d2 = squeeze(d_vals(:,2,:));
d3 = squeeze(d_vals(:,3,:));
d4 = squeeze(d_vals(:,4,:));
d5 = squeeze(d_vals(:,5,:));

q_raw = double(out.q.signals.values);
if size(q_raw,1) == 2
    q = q_raw;
else
    q = squeeze(q_raw)';
    if size(q,1) ~= 2, q = q'; end
end

qd_raw = double(out.q_dot.signals.values);
if size(qd_raw,1) == 2
    q_dot = qd_raw;
else
    q_dot = squeeze(qd_raw)';
    if size(q_dot,1) ~= 2, q_dot = q_dot'; end
end

% === LIMITAZIONE AL TEMPO MASSIMO ===
if isinf(t_max_anim)
    i_max = length(t);
else
    i_max = find(t <= t_max_anim, 1, 'last');
    if isempty(i_max)
        error('t_max_anim (%.2f s) e'' minore del primo campione (%.2f s).', ...
            t_max_anim, t(1));
    end
end

t  = t(1:i_max);
c1 = c1(:,1:i_max);  c2 = c2(:,1:i_max);
p1 = p1(:,1:i_max);  p2 = p2(:,1:i_max);
p3 = p3(:,1:i_max);  p4 = p4(:,1:i_max);  p5 = p5(:,1:i_max);
d1 = d1(:,1:i_max);  d2 = d2(:,1:i_max);
d3 = d3(:,1:i_max);  d4 = d4(:,1:i_max);  d5 = d5(:,1:i_max);
q     = q(:,    1:i_max);
q_dot = q_dot(:,1:i_max);

fprintf('Animazione limitata a t = %.2f s (campioni: %d / %d)\n', ...
    t(end), i_max, length(out.coms.time));

% === FREQUENZA DI SIMULAZIONE ===
if ~exist('omega','var')
    error('Variabile "omega" non trovata nel workspace.');
end
sim_frequency = omega / (2*pi);

% === VELOCITA' CORPI ===
vx_front = q_dot(1,:)';
vx_back  = q_dot(2,:)';
max_v_front = max(abs(vx_front)); if max_v_front == 0, max_v_front = 1; end
max_v_back  = max(abs(vx_back));  if max_v_back  == 0, max_v_back  = 1; end
arrow_length_base = 0.05;
arrow_min_length  = 0.015;

% === PARAMETRI ANIMAZIONE ===
skip_frames = 1;
min_dt      = 0.02;

% === CALCOLO ASSI FISSI ===
all_x = [p1(1,:) p2(1,:) p3(1,:) p4(1,:) p5(1,:) ...
         d1(1,:) d2(1,:) d3(1,:) d4(1,:) d5(1,:)];
all_y = [p1(2,:) p2(2,:) p3(2,:) p4(2,:) p5(2,:) ...
         d1(2,:) d2(2,:) d3(2,:) d4(2,:) d5(2,:)];

min_x = min(all_x); max_x = max(all_x);
min_y = min(all_y); max_y = max(all_y);
range_x  = max_x - min_x;
range_y  = max_y - min_y;
center_x = (min_x + max_x) / 2;
center_y = (min_y + max_y) / 2;

robot_w = max([p1(1,1) p2(1,1) p3(1,1) p4(1,1) p5(1,1)]) - ...
          min([p1(1,1) p2(1,1) p3(1,1) p4(1,1) p5(1,1)]);
robot_h = max([p1(2,1) p2(2,1) p3(2,1) p4(2,1) p5(2,1)]) - ...
          min([p1(2,1) p2(2,1) p3(2,1) p4(2,1) p5(2,1)]);
typical_robot_size = max(robot_w, robot_h);

motion_ratio = range_x / max(range_y, 1e-6);
if motion_ratio > 2.5
    half_x = range_x / 2 * 1.25;
    half_y = max(range_y / 2 * 1.15, typical_robot_size * 1.8);
else
    max_range = max(range_x, range_y);
    if max_range < 0.01, max_range = 0.1; end
    half_x = max_range / 2 * 1.3;
    half_y = max_range / 2 * 1.3;
end
min_half   = typical_robot_size * 1.4;
half_x     = max(half_x, min_half);
half_y     = max(half_y, min_half);
xlim_fixed = [center_x - half_x, center_x + half_x];
ylim_fixed = [center_y - half_y, center_y + half_y];

% === FIGURA ===
fig = figure('Position', [100 100 1400 800], 'Color', 'w', ...
    'Name', 'Robot Animation 2DOF - Interactive (Fixed View)', ...
    'NumberTitle', 'off');

fig.UserData = anim_state;

% === PULSANTI ===
uicontrol('Style','pushbutton','String','⏸ Pause', ...
    'Position',[20 20 100 30],'FontSize',10, ...
    'BackgroundColor',[0.95 0.95 0.95], ...
    'Callback',@(~,~) cb_pause(fig));
uicontrol('Style','pushbutton','String','▶ Resume', ...
    'Position',[130 20 100 30],'FontSize',10, ...
    'BackgroundColor',[0.95 0.95 0.95], ...
    'Callback',@(~,~) cb_resume(fig));
uicontrol('Style','pushbutton','String','↺ Restart', ...
    'Position',[240 20 100 30],'FontSize',10, ...
    'BackgroundColor',[0.95 0.95 0.95], ...
    'Callback',@(~,~) cb_restart(fig));
uicontrol('Style','pushbutton','String','⏹ Stop', ...
    'Position',[350 20 100 30],'FontSize',10, ...
    'BackgroundColor',[1 0.8 0.8], ...
    'Callback',@(~,~) cb_stop(fig));

uicontrol('Style','text','String','Speed:', ...
    'Position',[470 20 60 20],'FontSize',10,'BackgroundColor',[0.9 0.9 0.9]);
uicontrol('Style','slider', ...
    'Position',[540 20 120 20], ...
    'Min',0.1,'Max',2,'Value',anim_state.speed_factor, ...
    'BackgroundColor',[0.9 0.9 0.9], ...
    'Callback',@(src,~) cb_speed(src, fig));
uicontrol('Style','text','String','Slow','Position',[540 5 40 15], ...
    'FontSize',8,'BackgroundColor',[0.9 0.9 0.9]);
uicontrol('Style','text','String','Fast','Position',[620 5 40 15], ...
    'FontSize',8,'BackgroundColor',[0.9 0.9 0.9]);
lbl_speed = uicontrol('Style','text', ...
    'String',sprintf('%.1fx realtime', anim_state.speed_factor), ...
    'Position',[670 20 100 20],'FontSize',9,'BackgroundColor',[0.9 0.9 0.9], ...
    'ForegroundColor',[0 0.5 0]);
lbl_status = uicontrol('Style','text','String','Status: Ready', ...
    'Position',[780 20 280 20],'FontSize',10,'BackgroundColor',[0.9 0.9 0.9], ...
    'HorizontalAlignment','left');

fig.UserData.lbl_speed  = lbl_speed;
fig.UserData.lbl_status = lbl_status;

% === AXES ===
ax = axes('Position', [0.08 0.15 0.85 0.75]);
hold on; grid on; axis equal;
xlabel('X [m]','FontSize',11);
ylabel('Y [m]','FontSize',11);
xlim(xlim_fixed);
ylim(ylim_fixed);

range_x_ax = xlim_fixed(2) - xlim_fixed(1);
range_y_ax = ylim_fixed(2) - ylim_fixed(1);
ax_px_w    = 1400 * 0.85;
ax_px_h    = 800  * 0.75;
base_range = 2 * typical_robot_size * 1.5;
vsf        = min(ax_px_w/range_x_ax, ax_px_h/range_y_ax) / ...
             min(ax_px_w/base_range,  ax_px_h/base_range);

plot(c1(1,:),c1(2,:),'b:','LineWidth',1.2*vsf,'DisplayName','Front body future path');
plot(c2(1,:),c2(2,:),'r:','LineWidth',1.2*vsf,'DisplayName','Rear body future path');
h_traj_front_past = plot(nan,nan,'b-','LineWidth',2*vsf,'DisplayName','Front body traveled path');
h_traj_back_past  = plot(nan,nan,'r-','LineWidth',2*vsf,'DisplayName','Rear body traveled path');

h_front   = plot(nan,nan,'bo-','LineWidth',2.5*vsf,'MarkerSize',6*vsf, ...
    'MarkerFaceColor','b','DisplayName','Front body');
h_back    = plot(nan,nan,'ro-','LineWidth',2.5*vsf,'MarkerSize',6*vsf, ...
    'MarkerFaceColor','r','DisplayName','Rear body');
h_d4      = plot(nan,nan,'ro','LineWidth',2.5*vsf,'MarkerSize',6*vsf, ...
    'MarkerFaceColor','r','HandleVisibility','off');
h_d5      = plot(nan,nan,'ro','LineWidth',2.5*vsf,'MarkerSize',6*vsf, ...
    'MarkerFaceColor','r','HandleVisibility','off');
h_conn_d4 = plot(nan,nan,'r-','LineWidth',2.5*vsf,'HandleVisibility','off');
h_conn_d5 = plot(nan,nan,'r-','LineWidth',2.5*vsf,'HandleVisibility','off');

h_spring = gobjects(4,1);
spring_names = {'Spring p2-d2','Spring p5-d5','Spring p4-d4','Spring p3-d3'};
for k = 1:4
    h_spring(k) = plot(nan,nan,'k--','LineWidth',1.5*vsf,'DisplayName',spring_names{k});
end

h_mass      = plot(nan,nan,'bo','MarkerSize',16*vsf,'LineWidth',2*vsf, ...
    'MarkerFaceColor','b','MarkerEdgeColor','b','DisplayName','Concentrated mass p1');
h_vel_front = quiver(nan,nan,nan,nan,'b','LineWidth',2.5*vsf, ...
    'MaxHeadSize',1.0,'AutoScale','off','DisplayName','Front velocity');
h_vel_back  = quiver(nan,nan,nan,nan,'r','LineWidth',2.5*vsf, ...
    'MaxHeadSize',1.0,'AutoScale','off','DisplayName','Rear velocity');

plot(xlim_fixed,[0 0],'k--','LineWidth',1*vsf,'HandleVisibility','off');
plot(c1(1,1),c1(2,1),'b.','MarkerSize',10*vsf,'DisplayName','Start front');
plot(c2(1,1),c2(2,1),'r.','MarkerSize',10*vsf,'DisplayName','Start rear');
plot(c1(1,end),c1(2,end),'bx','MarkerSize',10*vsf,'LineWidth',2*vsf,'DisplayName','End front');
plot(c2(1,end),c2(2,end),'rx','MarkerSize',10*vsf,'LineWidth',2*vsf,'DisplayName','End rear');
legend('Location','northeastoutside','FontSize',9);

% === INFO INIZIALE ===
fprintf('=== ANIMATION STARTED (2DOF) ===\n');
fprintf('Simulation frequency : %.2f Hz\n', sim_frequency);
fprintf('Base animation speed : %.1fx realtime\n', anim_state.speed_factor);
fprintf('Animation time range : 0 -> %.2f s\n', t(end));
fprintf('Motion range X       : %.4f m\n', range_x);
fprintf('Motion range Y       : %.4f m (expected ~0 in 2DOF)\n', range_y);
fprintf('Controlli: Pause | Resume | Restart | Stop | Slider speed\n\n');

% === INIT LOOP ===
p_spring      = {p2, p5, p4, p3};
d_spring      = {d2, d5, d4, d3};
frames        = 1:skip_frames:length(t);
current_frame = 1;
front_past_x  = [];  front_past_y = [];
back_past_x   = [];  back_past_y  = [];
animation_running = true;
tic;

% === MAIN LOOP ===
while animation_running && ishandle(fig)

    st = fig.UserData;

    if st.restart
        st.restart    = false;
        st.paused     = false;
        fig.UserData  = st;
        current_frame = 1;
        front_past_x  = [];  front_past_y = [];
        back_past_x   = [];  back_past_y  = [];
        safe_set(fig, 'lbl_status', 'Status: Restart complete');
        fprintf('Animation restarted\n');
    end

    for k = current_frame:length(frames)

        if ~ishandle(fig), animation_running = false; break; end

        st = fig.UserData;
        if st.stop, animation_running = false; break; end

        while st.paused && ~st.stop && ishandle(fig)
            pause(0.05); drawnow;
            st = fig.UserData;
        end
        if ~ishandle(fig), animation_running = false; break; end
        if st.stop,        animation_running = false; break; end
        if st.restart,     break; end

        i             = frames(k);
        current_frame = k;

        front_past_x(end+1) = c1(1,i);
        front_past_y(end+1) = c1(2,i);
        back_past_x(end+1)  = c2(1,i);
        back_past_y(end+1)  = c2(2,i);
        set(h_traj_front_past,'XData',front_past_x,'YData',front_past_y);
        set(h_traj_back_past, 'XData',back_past_x, 'YData',back_past_y);

        set(h_front,'XData',[p4(1,i) p2(1,i) p1(1,i) p3(1,i) p5(1,i)], ...
                    'YData',[p4(2,i) p2(2,i) p1(2,i) p3(2,i) p5(2,i)]);
        set(h_back, 'XData',[d2(1,i) d1(1,i) d3(1,i)], ...
                    'YData',[d2(2,i) d1(2,i) d3(2,i)]);
        set(h_d4,     'XData',d4(1,i),'YData',d4(2,i));
        set(h_d5,     'XData',d5(1,i),'YData',d5(2,i));
        set(h_conn_d4,'XData',[d1(1,i) d4(1,i)],'YData',[d1(2,i) d4(2,i)]);
        set(h_conn_d5,'XData',[d1(1,i) d5(1,i)],'YData',[d1(2,i) d5(2,i)]);

        for j = 1:4
            set(h_spring(j), ...
                'XData',[p_spring{j}(1,i) d_spring{j}(1,i)], ...
                'YData',[p_spring{j}(2,i) d_spring{j}(2,i)]);
        end
        set(h_mass,'XData',p1(1,i),'YData',p1(2,i));

        vf = abs(vx_front(i));
        vb = abs(vx_back(i));
        if vf > 1e-4
            L_f = arrow_min_length+(arrow_length_base-arrow_min_length)*(vf/max_v_front);
            set(h_vel_front,'XData',p1(1,i),'YData',p1(2,i)+0.01, ...
                'UData',sign(vx_front(i))*L_f,'VData',0);
        else
            set(h_vel_front,'UData',0,'VData',0);
        end
        if vb > 1e-4
            L_b = arrow_min_length+(arrow_length_base-arrow_min_length)*(vb/max_v_back);
            set(h_vel_back,'XData',d1(1,i),'YData',d1(2,i)+0.01, ...
                'UData',sign(vx_back(i))*L_b,'VData',0);
        else
            set(h_vel_back,'UData',0,'VData',0);
        end

        title(ax, sprintf(['Robot Animation 2DOF  |  f = %.2f Hz  |  ' ...
            't = %.3f / %.2f s  (%.1f%% complete)\n' ...
            'x1 = %.4f m   x2 = %.4f m   \\Deltax1 = %+.4f m'], ...
            sim_frequency, t(i), t(end), i/length(t)*100, ...
            q(1,i), q(2,i), q(1,i)-q(1,1)), 'FontSize',11);

        safe_set(fig, 'lbl_status', sprintf('Status: %.1f%% complete', i/length(t)*100));
        drawnow;

        st = fig.UserData;
        if k < length(frames)
            next_i         = frames(k+1);
            pause_duration = max((t(next_i)-t(i)) / st.speed_factor, min_dt);
            t_start        = tic;
            while toc(t_start) < pause_duration && ishandle(fig)
                st = fig.UserData;
                if st.paused || st.stop || st.restart, break; end
                pause(0.01);
            end
            if ~ishandle(fig), break; end
            if fig.UserData.restart, break; end
        end
    end

    if ishandle(fig)
        st = fig.UserData;
        if ~st.restart && ~st.stop
            animation_running = false;
        end
    else
        animation_running = false;
    end
end

% === FINE ===
if ~ishandle(fig)
    fprintf('Figura chiusa dall''utente.\n');
elseif fig.UserData.stop
    fprintf('Animation stopped by user.\n');
else
    elapsed = toc;
    fprintf('\n=== ANIMATION COMPLETED ===\n');
    fprintf('Total wall time       : %.2f s\n', elapsed);
    fprintf('Simulation time shown : %.2f s\n', t(end));
    fprintf('Actual playback speed : %.2fx realtime\n', t(end)/elapsed);
    fprintf('Simulation frequency  : %.1f Hz\n', sim_frequency);
    fprintf('\n--- POSIZIONI FINALI (t = %.3f s) ---\n', t(end));
    fprintf('Corpo anteriore  x1 = %.6f m\n', q(1,end));
    fprintf('Corpo posteriore x2 = %.6f m\n', q(2,end));
    fprintf('Distanza corpi   d  = %.6f m\n', q(2,end)-q(1,end));
    fprintf('\n--- SPOSTAMENTI ---\n');
    fprintf('Delta x1 : %+.6f m\n', q(1,end)-q(1,1));
    fprintf('Delta x2 : %+.6f m\n', q(2,end)-q(2,1));
    fprintf('Velocita'' media sistema : %.4f mm/s\n', ...
        1e3 * mean(0.5*(vx_front + vx_back)));
    safe_set(fig, 'lbl_status', 'Status: Animation complete');
end
fprintf('Animation finished.\n');

% =========================================================
% HELPER: aggiorna label solo se fig e handle sono validi
% =========================================================
function safe_set(fig, field, str)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    if isfield(st, field) && ishandle(st.(field))
        set(st.(field), 'String', str);
    end
end

% =========================================================
% CALLBACKS - ricevono solo fig, leggono/scrivono UserData
% =========================================================
function cb_pause(fig)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    st.paused    = true;
    fig.UserData = st;
    safe_set(fig, 'lbl_status', 'Status: Paused');
    fprintf('Animation paused\n');
end

function cb_resume(fig)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    st.paused    = false;
    fig.UserData = st;
    safe_set(fig, 'lbl_status', 'Status: Running');
    fprintf('Animation resumed\n');
end

function cb_restart(fig)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    st.restart   = true;
    st.stop      = false;
    st.paused    = false;
    fig.UserData = st;
    safe_set(fig, 'lbl_status', 'Status: Restarting...');
    fprintf('Restarting animation...\n');
end

function cb_stop(fig)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    st.stop      = true;
    st.paused    = false;
    fig.UserData = st;
    safe_set(fig, 'lbl_status', 'Status: Stopped');
    fprintf('Animation stopped by user\n');
end

function cb_speed(src, fig)
    if ~ishandle(fig), return; end
    st = fig.UserData;
    st.speed_factor = src.Value;
    fig.UserData    = st;
    safe_set(fig, 'lbl_speed',  sprintf('%.1fx realtime', st.speed_factor));
    safe_set(fig, 'lbl_status', sprintf('Status: Speed %.1fx', st.speed_factor));
    fprintf('Speed changed to %.1fx realtime\n', st.speed_factor);
end