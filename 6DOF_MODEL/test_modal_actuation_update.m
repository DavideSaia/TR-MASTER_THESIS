function results = test_modal_actuation_update(gain_matrix, phase_matrix, omega_n, varargin)
% =========================================================================
% MODAL ACTUATION TEST FUNCTION
% Supports two operating modes selected via kList:
%
%   k <= N_MODES  (modal tests)
%     Actuation gains and phases are taken from gain_matrix(:,k) and
%     phase_matrix(:,k). Friction variants are generated automatically
%     from the modal eigenvector PhiMatrix(:,k) via Cartesian product
%     across participating axes (X, Y, Rot). Up to 3x3x3 = 27 runs.
%
%   k > N_MODES   (non-modal heuristic tests)
%     Actuation patterns are NOT derived from eigenvectors. Instead a
%     built-in library of physically motivated phase/gain patterns is
%     used. Each library entry targets a specific axis combination
%     (X+Rot, X+Y, Y+Rot) with phases designed to excite asymmetric or
%     coupled motion. The full Cartesian-product friction variant logic
%     is reused, but the "active axes" are declared explicitly per test
%     rather than inferred from Phi.
%
%     The library index maps k to test (k - N_MODES):
%       k = N_MODES+1  -> library test 1
%       k = N_MODES+2  -> library test 2
%       ...
%     where N_MODES = length(omega_n).
%
%     The library can be replaced entirely by passing 'NonModalTests'.
%
% =========================================================================
% INPUTS:
%   gain_matrix   : 4 x M matrix — normalised gains (0..1) for DE1-DE4,
%                   one column per modal test (modal path only).
%   phase_matrix  : 4 x M matrix — phase [rad] for DE1-DE4 (modal path).
%   omega_n       : 1 x M vector — natural frequencies [rad/s].
%
% OPTIONAL PARAMETERS (name-value pairs):
%   'ModelName'      : Simulink model name (default: 'tensegrity_modal_6DOF')
%   'kList'          : Modes / tests to run  (default: [4 5 6])
%                      Values <= length(omega_n) -> modal test
%                      Values >  length(omega_n) -> non-modal library test
%   'PhiMatrix'      : 6 x M mass-normalised eigenvector matrix
%                      Rows: x1 y1 alpha1 x2 y2 alpha2
%   'MuMin'          : Low  friction coeff  (default: 0.05)
%   'MuMax'          : High friction coeff  (default: 10.0)
%   'NonModalOmega'  : Frequency [rad/s] used for all non-modal tests
%                      (default: mean of omega_n)
%   'NonModalTests'  : Struct array overriding the built-in library.
%                      Each element must have fields:
%                        .label        string  — human-readable test name
%                        .gains        [4x1]   — DE gains  (0..1)
%                        .phases       [4x1]   — DE phases [rad]
%                        .active_axes  string  — any subset of 'X','Y','R'
%                                               e.g. 'XR', 'XY', 'YR', 'XYR'
%                      Axes listed in active_axes get 3 friction variants
%                      (sym / low_pos / low_neg); unlisted axes are fixed
%                      at mu_max regardless of phi.
%
% OUTPUT:
%   results : struct array, one element per entry in kList, fields:
%               .k          — k index used
%               .test_label — 'modal' or the non-modal test label
%               .runs       — struct array (one per friction variant):
%                               .label    string
%                               .q_delta  [6x1] mm (x,y) / rad (alpha)
%                               .v_mean   [6x1] mm/s or rad/s
%                               .v_max    [6x1]
%                               .v_min    [6x1]
%
% FRICTION PARAMETER VECTOR  mu_params [15x1]:
%    1  mu_s_x_fwd      X static,  forward  (+vx)
%    2  mu_c_x_fwd      X kinetic, forward  (+vx)
%    3  mu_s_x_bwd      X static,  backward (-vx)
%    4  mu_c_x_bwd      X kinetic, backward (-vx)
%    5  mu_s_y_right    Y static,  right    (+vy)
%    6  mu_c_y_right    Y kinetic, right    (+vy)
%    7  mu_s_y_left     Y static,  left     (-vy)
%    8  mu_c_y_left     Y kinetic, left     (-vy)
%    9  mu_s_rot_cw     Rot static,  clockwise        (+omega)
%   10  mu_c_rot_cw     Rot kinetic, clockwise        (+omega)
%   11  mu_s_rot_ccw    Rot static,  counter-clockwise (-omega)
%   12  mu_c_rot_ccw    Rot kinetic, counter-clockwise (-omega)
%   13  alpha_fric      Stribeck transition scale (v^2)
%   14  beta_fric       directional tanh steepness
%   15  d_visc_base     linear viscous coefficient
% =========================================================================

% -------------------------------------------------------------------------
%  INPUT PARSER
% -------------------------------------------------------------------------
p = inputParser();
p.addRequired('gain_matrix',  @(x) isnumeric(x) && size(x,1)==4);
p.addRequired('phase_matrix', @(x) isnumeric(x) && size(x,1)==4);
p.addRequired('omega_n',      @(x) isnumeric(x) && ~isempty(x));

p.addParameter('ModelName',     'tensegrity_modal_6DOF', @ischar);
p.addParameter('kList',         [4 5 6],  @isnumeric);
p.addParameter('PhiMatrix',     [],       @(x) isempty(x) || size(x,1)==6);
% p.addParameter('MuMin',         0.05,     @(x) isnumeric(x) && isscalar(x));
p.addParameter('MuMin',         0.01,     @(x) isnumeric(x) && isscalar(x));
% p.addParameter('MuMax',         10.0,     @(x) isnumeric(x) && isscalar(x));
p.addParameter('MuMax',         10.0,     @(x) isnumeric(x) && isscalar(x));
p.addParameter('NonModalOmega', [],       @(x) isempty(x) || (isnumeric(x) && isscalar(x)));
p.addParameter('NonModalTests', [],       @(x) isempty(x) || isstruct(x));

p.parse(gain_matrix, phase_matrix, omega_n, varargin{:});
opts = p.Results;

warning('off','all');

modelName = opts.ModelName;
if ~bdIsLoaded(modelName)
    load_system(modelName);
end

subsys  = [modelName '/Sinusodal signal'];
kList   = opts.kList;
N_MODES = length(omega_n);   % number of modal columns in gain/phase matrices

% -------------------------------------------------------------------------
%  AUTO-LOAD PhiMatrix
% -------------------------------------------------------------------------
if isempty(opts.PhiMatrix)
    if evalin('base','exist(''Phi'',''var'')')
        opts.PhiMatrix = evalin('base','Phi');
        fprintf('[AUTO] PhiMatrix loaded from base workspace\n');
    else
        warning('[WARN] PhiMatrix not provided and not in workspace. Modal tests will fail.');
    end
end

% -------------------------------------------------------------------------
%  NON-MODAL FREQUENCY
%  Default: mean of omega_n (a reasonable mid-range excitation frequency).
% -------------------------------------------------------------------------
if isempty(opts.NonModalOmega)
    opts.NonModalOmega = mean(omega_n);
    fprintf('[AUTO] NonModalOmega set to mean(omega_n) = %.4f rad/s\n', opts.NonModalOmega);
end

% -------------------------------------------------------------------------
%  NON-MODAL TEST LIBRARY
%  Built-in library of heuristic actuation patterns.
%  Each entry targets an axis combination with a specific phase pattern
%  designed to produce directed or coupled motion without relying on Phi.
%
%  Phase notation for 4 DEs:  DE1-DE4 mapped to [front-left, front-right,
%                                                  rear-left,  rear-right]
%  (actual physical mapping depends on the Simulink model wiring).
%
%  active_axes field drives friction variant generation:
%    'X'  -> 3 variants on X only
%    'Y'  -> 3 variants on Y only
%    'R'  -> 3 variants on Rot only
%    'XR' -> Cartesian product X x Rot  (3x3 = 9 variants)
%    'XY' -> Cartesian product X x Y    (3x3 = 9 variants)
%    'YR' -> Cartesian product Y x Rot  (3x3 = 9 variants)
%    'XYR'-> full Cartesian product      (3x3x3 = 27 variants)
% -------------------------------------------------------------------------
if isempty(opts.NonModalTests)
    opts.NonModalTests = buildDefaultNonModalLibrary();
end

% =========================================================================
%  MAIN LOOP
% =========================================================================
results = repmat(struct('k',[],'test_label',[],'runs',[]), length(kList), 1);

for ik = 1:length(kList)

    k = kList(ik);

    fprintf('\n\n====================================================\n');

    if k <= N_MODES
        % =================================================================
        %  MODAL PATH  (k <= N_MODES)
        % =================================================================
        fprintf('[INFO] MODAL TEST  k=%d | omega_n = %.4f rad/s\n', k, omega_n(k));

        gains_col  = gain_matrix(:,k);
        phases_col = phase_matrix(:,k);
        omega_sel  = omega_n(k);
        test_label = sprintf('modal_k%d', k);

        % Set gains and phases on Simulink blocks
        applyActuationPattern(subsys, gains_col, phases_col, omega_sel);

        % Build friction variant list from eigenvector
        muList = buildMuListFromPhi(opts.PhiMatrix, k, opts.MuMin, opts.MuMax);

    else
        % =================================================================
        %  NON-MODAL PATH  (k > N_MODES)
        % =================================================================
        lib_idx = k - N_MODES;   % index into the non-modal library

        if lib_idx > length(opts.NonModalTests)
            fprintf('[SKIP] k=%d -> library index %d out of range (%d tests available). Skipping.\n', ...
                    k, lib_idx, length(opts.NonModalTests));
            results(ik).k          = k;
            results(ik).test_label = 'skipped';
            results(ik).runs       = struct();
            continue
        end

        nm_test   = opts.NonModalTests(lib_idx);
        omega_sel = opts.NonModalOmega;

        fprintf('[INFO] NON-MODAL TEST  k=%d | lib_idx=%d | label="%s"\n', ...
                k, lib_idx, nm_test.label);
        fprintf('       omega = %.4f rad/s\n', omega_sel);
        fprintf('       gains  = [%s]\n', num2str(nm_test.gains(:)', '%.2f '));
        fprintf('       phases = [%s] rad\n', num2str(nm_test.phases(:)', '%.4f '));
        fprintf('       active_axes = ''%s''\n', nm_test.active_axes);

        test_label = nm_test.label;

        % Apply the non-modal actuation pattern to Simulink
        applyActuationPattern(subsys, nm_test.gains, nm_test.phases, omega_sel);

        % Build friction variant list from declared active axes
        % (uses a synthetic phi that forces the requested axes active)
        muList = buildMuListFromActiveAxes(nm_test.active_axes, opts.MuMin, opts.MuMax);
    end

    fprintf('[INFO] Total friction variants: %d\n', length(muList));

    % =====================================================================
    %  SIMULATION LOOP OVER FRICTION VARIANTS
    % =====================================================================
    mode_runs = struct();

    for r = 1:length(muList)

        mu_params = muList{r}.params;
        run_label = muList{r}.label;

        assignin('base','mu_params', mu_params);

        fprintf('\n[RUN %d/%d | k=%d]  %s\n', r, length(muList), k, run_label);
        printMuTable(mu_params);

        simOut = sim(modelName);

        % -----------------------------------------------------------------
        %  ROBUST q EXTRACTION
        % -----------------------------------------------------------------
        q_raw = simOut.q.signals.values;
        t     = simOut.q.time(:)';

        if ndims(q_raw) == 3,     q = squeeze(q_raw);  else,  q = q_raw;  end
        if size(q,1) > size(q,2), q = q';  end
        if size(q,1) ~= 6
            fprintf('[WARNING] q has %d rows instead of 6. Truncating.\n', size(q,1));
            q = q(1:6,:);
        end

        fprintf('[INFO] q: %d DOF x %d samples\n', size(q,1), size(q,2));

        % -----------------------------------------------------------------
        %  DELTA POSITION
        % -----------------------------------------------------------------
        q_delta    = q(:,end) - q(:,1);
        q_delta_mm = q_delta;
        q_delta_mm([1 2 4 5]) = q_delta_mm([1 2 4 5]) * 1000;   % x,y -> mm

        % -----------------------------------------------------------------
        %  VELOCITY (smoothed finite differences)
        % -----------------------------------------------------------------
        window   = 7;
        q_smooth = zeros(size(q));
        for ii = 1:6
            q_smooth(ii,:) = movmean(q(ii,:), window, 2, 'Endpoints','shrink');
        end
        v = zeros(size(q));
        for ii = 1:6
            v(ii,:) = gradient(q_smooth(ii,:), t);
        end
        v_mm = v;
        v_mm([1 2 4 5],:) = v_mm([1 2 4 5],:) * 1000;

        v_mean = mean(v_mm, 2);
        v_max  = max(v_mm,  [], 2);
        v_min  = min(v_mm,  [], 2);

        % -----------------------------------------------------------------
        %  RESULTS TABLE
        % -----------------------------------------------------------------
        fprintf('\n[RESULTS | k=%d | run=%d | %s]\n', k, r, run_label);
        fprintf('-----------------------------------------------------------------------\n');
        fprintf('Body|DOF | DeltaPos[mm/rad]     | Vel_mean[mm/s]    | Vel_max   | Vel_min\n');
        fprintf('-----------------------------------------------------------------------\n');
        dof_lbl = {'1|x','1|y','1|a','2|x','2|y','2|a'};
        for ii = 1:6
            if ismember(ii,[3 6])
                fprintf('%s | %+.6f      | %+.6f     | %+.6f     | %+.6f\n', ...
                    dof_lbl{ii}, q_delta(ii), v_mean(ii), v_max(ii), v_min(ii));
            else
                fprintf('%s | %+.4f        | %+.4f       | %+.4f       | %+.4f\n', ...
                    dof_lbl{ii}, q_delta_mm(ii), v_mean(ii), v_max(ii), v_min(ii));
            end
        end
        fprintf('-----------------------------------------------------------------------\n');

        mode_runs(r).label   = run_label;
        mode_runs(r).q_delta = q_delta_mm;
        mode_runs(r).v_mean  = v_mean;
        mode_runs(r).v_max   = v_max;
        mode_runs(r).v_min   = v_min;
    end

    results(ik).k          = k;
    results(ik).test_label = test_label;
    results(ik).runs       = mode_runs;
end

fprintf('\n[DONE] All tests completed. kList = %s\n', mat2str(kList));

end


% =========================================================================
%  APPLY ACTUATION PATTERN TO SIMULINK BLOCKS
%  Sets gains, phases and frequency on DE1-DE4 sine generators.
% =========================================================================
function applyActuationPattern(subsys, gains, phases, omega)

for i = 1:4
    amp = gains(i);
    set_param([subsys '/' sprintf('gains_1.%d',i)], 'Gain', num2str(amp));
    set_param([subsys '/' sprintf('gains_%d',  i)], 'Gain', num2str(amp));
    fprintf('[SET] gain  DE%d = %.4f\n', i, amp);
end

for i = 1:4
    ph = phases(i);
    if     abs(ph)      < 1e-6,  ph_r = 0;
    elseif abs(ph - pi) < 1e-6,  ph_r = pi;
    else,                         ph_r = pi * round(ph / pi);
    end
    blk = [subsys '/' sprintf('Sine Wave%d', i)];
    set_param(blk, 'Frequency',  num2str(omega));
    set_param(blk, 'Phase',      num2str(ph_r));
    set_param(blk, 'SampleTime','0');
    fprintf('[SET] phase DE%d = %.5f rad\n', i, ph_r);
end

end


% =========================================================================
%  MODAL FRICTION VARIANT BUILDER
%  Infers active axes from eigenvector PhiMatrix(:,k).
%  Returns cell array of structs {.params [15x1], .label string}.
% =========================================================================
function muList = buildMuListFromPhi(PhiMatrix, k, mu_min, mu_max)

phi   = PhiMatrix(:,k);
phi_x = abs(phi(1)) + abs(phi(4));
phi_y = abs(phi(2)) + abs(phi(5));
phi_r = abs(phi(3)) + abs(phi(6));
th    = 1e-6;

mu_base_x   = (phi_x > th)*mu_min + (phi_x <= th)*mu_max;
mu_base_y   = (phi_y > th)*mu_min + (phi_y <= th)*mu_max;
mu_base_rot = (phi_r > th)*mu_min + (phi_r <= th)*mu_max;

fprintf('\n[MU-PHI k=%d]  phi_x=%.4f  phi_y=%.4f  phi_r=%.4f\n', k, phi_x, phi_y, phi_r);
fprintf('  mu_base: x=%.4f  y=%.4f  rot=%.4f\n', mu_base_x, mu_base_y, mu_base_rot);

X_vars = makeAxisVariants('X', phi_x > th, mu_base_x, mu_min, mu_max);
Y_vars = makeAxisVariants('Y', phi_y > th, mu_base_y, mu_min, mu_max);
R_vars = makeAxisVariants('R', phi_r > th, mu_base_rot, mu_min, mu_max);

muList = cartesianProduct(X_vars, Y_vars, R_vars);

end


% =========================================================================
%  NON-MODAL FRICTION VARIANT BUILDER
%  Active axes are declared explicitly via the active_axes string.
%  Axes listed as active get 3 variants (sym/low_pos/low_neg) with mu_min
%  as the base. Axes not listed are fixed at mu_max.
%
%  active_axes : string, any combination of 'X', 'Y', 'R'
%                e.g. 'XR', 'XY', 'YR', 'XYR'
% =========================================================================
function muList = buildMuListFromActiveAxes(active_axes, mu_min, mu_max)

x_active = contains(active_axes, 'X');
y_active = contains(active_axes, 'Y');
r_active = contains(active_axes, 'R');

fprintf('\n[MU-NONMODAL]  active_axes=''%s''  -> X=%d  Y=%d  R=%d\n', ...
        active_axes, x_active, y_active, r_active);

% For active axes the base value is mu_min (participant); for inactive mu_max.
X_vars = makeAxisVariants('X', x_active, mu_min*(x_active) + mu_max*(~x_active), mu_min, mu_max);
Y_vars = makeAxisVariants('Y', y_active, mu_min*(y_active) + mu_max*(~y_active), mu_min, mu_max);
R_vars = makeAxisVariants('R', r_active, mu_min*(r_active) + mu_max*(~r_active), mu_min, mu_max);

muList = cartesianProduct(X_vars, Y_vars, R_vars);

end


% =========================================================================
%  AXIS VARIANT FACTORY
%  Returns a 1x3 (active) or 1x1 (inactive) cell array of variant structs.
%
%  Fields per variant:
%    .tag  string     short label  (e.g. 'X_sym', 'Y_right_low')
%    .s    [1x2]      [mu_pos_static   mu_neg_static ]
%    .c    [1x2]      [mu_pos_kinetic  mu_neg_kinetic]
%
%  Convention — positive / negative direction:
%    X  :  pos = forward  (+vx),   neg = backward (-vx)
%    Y  :  pos = right    (+vy),   neg = left     (-vy)
%    R  :  pos = cw       (+omega),neg = ccw      (-omega)
% =========================================================================
function vars = makeAxisVariants(axis_name, is_active, mu_base, mu_min, mu_max)

if is_active
    % Three variants: symmetric, low on positive side, low on negative side
    vars = { ...
        struct('tag', [axis_name '_sym'],     's',[mu_base mu_base], 'c',[mu_base mu_base]), ...
        struct('tag', [axis_name '_pos_low'], 's',[mu_min  mu_max ], 'c',[mu_min  mu_max ]), ...
        struct('tag', [axis_name '_neg_low'], 's',[mu_max  mu_min ], 'c',[mu_max  mu_min ])  ...
    };
    fprintf('  [%s] active   -> 3 variants (sym | pos_low | neg_low)\n', axis_name);
else
    % Single fixed variant: both sides at mu_max (no net motion expected)
    vars = { struct('tag', [axis_name '_fix'], 's',[mu_max mu_max], 'c',[mu_max mu_max]) };
    fprintf('  [%s] inactive -> fixed at mu_max\n', axis_name);
end

end


% =========================================================================
%  CARTESIAN PRODUCT
%  Combines three per-axis variant cell arrays into a flat muList.
%  Each element: struct with .params [15x1] and .label string.
%
%  mu_params layout (15 elements):
%   [1-4]  X  : s_fwd  c_fwd  s_bwd  c_bwd
%   [5-8]  Y  : s_right c_right s_left c_left
%   [9-12] R  : s_cw  c_cw  s_ccw  c_ccw
%   [13]   alpha_fric   [14] beta_fric   [15] d_visc
% =========================================================================
function muList = cartesianProduct(X_vars, Y_vars, R_vars)

% Default transition/viscous parameters
alpha_fric = 8112.9;
beta_fric  = 23.6770;
d_visc     = 0.005;
% alpha_fric = 1.0;
% beta_fric  = 0.1;
% d_visc     = 0.005;


n_total = length(X_vars) * length(Y_vars) * length(R_vars);
muList  = cell(n_total, 1);

idx = 0;
for ix = 1:length(X_vars)
    xv = X_vars{ix};
    for iy = 1:length(Y_vars)
        yv = Y_vars{iy};
        for ir = 1:length(R_vars)
            rv = R_vars{ir};
            idx = idx + 1;

            params = [ xv.s(1)  xv.c(1)  xv.s(2)  xv.c(2) ...   % X  pos(fwd)/neg(bwd)
                       yv.s(1)  yv.c(1)  yv.s(2)  yv.c(2) ...   % Y  pos(right)/neg(left)
                       rv.s(1)  rv.c(1)  rv.s(2)  rv.c(2) ...   % R  pos(cw)/neg(ccw)
                       alpha_fric  beta_fric  d_visc ]';

            label = sprintf('%s | %s | %s', xv.tag, yv.tag, rv.tag);
            muList{idx} = struct('params', params, 'label', label);

            fprintf('  [variant %2d/%2d]  %s\n', idx, n_total, label);
        end
    end
end

end


% =========================================================================
%  BUILT-IN NON-MODAL TEST LIBRARY
%
%  Returns a struct array. Each entry represents one physically motivated
%  non-modal actuation pattern. All gains are 1.0 (maximum amplitude).
%
%  Phase conventions used across the library:
%   - Alternating  [0 pi 0 pi]    : front/rear out-of-phase -> X excitation
%   - Quadrature   [0 pi/2 pi 3pi/2]: sequential activation -> rotation
%   - Lateral      [0 0 pi pi]    : left/right split -> Y excitation
%   - Mixed combos : combinations of the above
%
%  active_axes drives which friction axes get 3 variants in Cartesian product:
%   'XR'  -> 9 variants,  'XY' -> 9 variants,  'YR' -> 9 variants
%   'XYR' -> 27 variants
%
%  HOW TO ADD CUSTOM TESTS:
%   Pass 'NonModalTests', my_struct_array to test_modal_actuation.
%   Each struct must have: .label .gains(4x1) .phases(4x1) .active_axes
% =========================================================================
function lib = buildDefaultNonModalLibrary()

g1 = ones(4,1);   % all gains = 1.0

% ------------------------------------------------------------------
%  GROUP A — X + ROTATION  (XR)
%  Target: coupled forward/backward motion with simultaneous rotation.
%  Phase patterns generate an asymmetric peristaltic wave that can
%  produce net displacement in X while spinning the body.
% ------------------------------------------------------------------

% A1: Alternating front/rear, symmetric left/right -> pure X excitation
%     baseline for X+Rot group (symmetric, expect no net rotation)
lib(1).label       = 'A1_XRot_alternating_sym';
lib(1).gains       = g1;
lib(1).phases      = [0; pi; 0; pi];   % DE1,DE3 in phase / DE2,DE4 in phase -> X
lib(1).active_axes = 'XR';

% A2: Diagonal pattern -> couples X and clockwise rotation
%     DE1(front-left) and DE4(rear-right) in phase, others pi-shifted
lib(2).label       = 'A2_XRot_diagonal_CW';
lib(2).gains       = g1;
lib(2).phases      = [0; pi; pi; 0];   % main diagonal in phase -> CW bias
lib(2).active_axes = 'XR';

% A3: Anti-diagonal -> couples X and counter-clockwise rotation
lib(3).label       = 'A3_XRot_diagonal_CCW';
lib(3).gains       = g1;
lib(3).phases      = [pi; 0; 0; pi];   % anti-diagonal in phase -> CCW bias
lib(3).active_axes = 'XR';

% A4: Sequential quadrature (peristaltic) -> X + rotation coupling
%     DE1 leads DE2 leads DE3 leads DE4 each by pi/2
lib(4).label       = 'A4_XRot_quadrature_seq';
lib(4).gains       = g1;
lib(4).phases      = [0; pi/2; pi; 3*pi/2];
lib(4).active_axes = 'XR';

% A5: Reverse quadrature -> opposite rotation direction
lib(5).label       = 'A5_XRot_quadrature_rev';
lib(5).gains       = g1;
lib(5).phases      = [0; 3*pi/2; pi; pi/2];
lib(5).active_axes = 'XR';

% ------------------------------------------------------------------
%  GROUP B — X + Y  (XY)
%  Target: simultaneous translational excitation in both X and Y.
%  Phase offset between left and right DEs generates lateral component.
% ------------------------------------------------------------------

% B1: Left side 0, right side pi/2 -> X dominant with Y component
lib(6).label       = 'B1_XY_LR_quarter';
lib(6).gains       = g1;
lib(6).phases      = [0; pi/2; 0; pi/2];   % right DE quarter-shifted vs left
lib(6).active_axes = 'XY';

% B2: Left side 0, right side 3pi/2 -> X dominant, Y opposite direction
lib(7).label       = 'B2_XY_LR_quarter_rev';
lib(7).gains       = g1;
lib(7).phases      = [0; 3*pi/2; 0; 3*pi/2];
lib(7).active_axes = 'XY';

% B3: Front in phase, rear pi-shifted, left/right pi/2-shifted
%     Combines X peristaltic with lateral push
lib(8).label       = 'B3_XY_mixed_quarter';
lib(8).gains       = g1;
lib(8).phases      = [0; pi/2; pi; 3*pi/2];
lib(8).active_axes = 'XY';

% B4: Lateral split only [0 0 pi pi] -> strong Y, weak X
%     (front pair in phase / rear pair in phase, left vs right opposed)
lib(9).label       = 'B4_XY_lateral_split';
lib(9).gains       = g1;
lib(9).phases      = [0; 0; pi; pi];   % left front+rear vs right front+rear
lib(9).active_axes = 'XY';

% ------------------------------------------------------------------
%  GROUP C — Y + ROTATION  (YR)
%  Target: lateral displacement with simultaneous yaw rotation.
%  These patterns have zero net X excitation by symmetry.
% ------------------------------------------------------------------

% C1: Front in phase, rear pi-shifted, left/right in phase
%     Produces yaw (no X), lateral component from imbalance
lib(10).label       = 'C1_YRot_front_rear_pi';
lib(10).gains       = g1;
lib(10).phases      = [0; 0; pi; pi];   % front pair vs rear pair -> yaw
lib(10).active_axes = 'YR';

% C2: Left in phase, right pi-shifted -> lateral + yaw
lib(11).label       = 'C2_YRot_left_right_pi';
lib(11).gains       = g1;
lib(11).phases      = [0; pi; 0; pi];
lib(11).active_axes = 'YR';

% C3: Quadrature front-to-rear, same left/right -> Y + CCW rotation
lib(12).label       = 'C3_YRot_quadrature_CCW';
lib(12).gains       = g1;
lib(12).phases      = [0; pi/2; pi/2; 0];
lib(12).active_axes = 'YR';

% C4: Reverse quadrature -> Y + CW rotation
lib(13).label       = 'C4_YRot_quadrature_CW';
lib(13).gains       = g1;
lib(13).phases      = [pi/2; 0; 0; pi/2];
lib(13).active_axes = 'YR';

% C5: All DEs in phase (uniform expansion) -> pure lateral if geometry breaks symmetry
lib(14).label       = 'C5_YRot_uniform';
lib(14).gains       = g1;
lib(14).phases      = [0; 0; 0; 0];
lib(14).active_axes = 'YR';

end


% =========================================================================
%  PRINT MU TABLE — all 15 friction parameters
% =========================================================================
function printMuTable(mu)
names = { 'mu_s_x_fwd',   'mu_c_x_fwd',   'mu_s_x_bwd',   'mu_c_x_bwd',   ...
          'mu_s_y_right',  'mu_c_y_right',  'mu_s_y_left',   'mu_c_y_left',  ...
          'mu_s_rot_cw',   'mu_c_rot_cw',   'mu_s_rot_ccw',  'mu_c_rot_ccw', ...
          'alpha_fric',    'beta_fric',     'd_visc' };
for i = 1:length(mu)
    fprintf('  %-16s = %.4f\n', names{i}, mu(i));
end
end