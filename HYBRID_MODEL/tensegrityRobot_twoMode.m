classdef tensegrityRobot_twoMode < HybridSystem
    
    properties
        M; D; J; Fc; G; u_t;

        % Precomputed normal forces (performance optimization)
        Fn;
    end

    % Define constant properties that cannot be modified (i.e., "immutable").
    properties(SetAccess = immutable) 
        % The index of 'height' component 
        % within the state vector 'x'. 
        pos_front_index = 1;
        pos_rear_index  = 2;
        vel_front_index = 3;
        vel_rear_index  = 4;
        coeff_front_idx = 5;
        coeff_back_idx  = 6;
        
    end

    methods 
        function this = tensegrityRobot_twoMode()
            % Constructor for instances of the system.

            % Call the constructor for the HybridSystem superclass and
            % pass it the state dimension. This is not strictly necessary, 
            % but it enables more error checking.
            state_dim = 6;
            this = this@HybridSystem(state_dim);
        end

        % ==========================================================
        % INTERNAL DYNAMICS FUNCTION (PERFORMANCE CRITICAL)
        % ==========================================================
        function acc = computeDynamics(this, x1, x2, v, s, t)
            % Computes acceleration for each body according to its
            % discrete mode s = [s1; s2]:
            %
            %   s_i = 1 → SLIP:  body moves, kinetic RegCoulomb friction
            %   s_i = 0 → STICK: body is locked, static friction balances
            %                    external forces up to Fn*mu_s_fwd (clamped)
            %
            % Fc = [mu_s_fwd, mu_c_fwd, alpha]
            %   mu_s_fwd : static friction coefficient  (>= mu_c_fwd)
            %   mu_c_fwd : kinetic friction coefficient
            %   alpha    : transition sharpness [1/(m/s)^2]
            %              trans(vx) = 1 - tanh(alpha * vx^2)
            %              → 1 at vx=0 (stick), decays for |vx|>>1/sqrt(alpha)
            %
            % D = d_KV : scalar Kelvin-Voigt damping coefficient

            J_eval = this.J(x1, x2);
            u_eval = [1;3;3;1] .* this.u_t(t);
            G_eval = this.G(x1, x2);

            mu_s_fwd = this.Fc(1);
            mu_c_fwd = this.Fc(2);
            alpha    = this.Fc(3);
            beta_s   = min(3 * sqrt(alpha), 200.0);

            % ======================================================
            % KELVIN-VOIGT DAMPING (ACTUATION SPACE, ALWAYS ACTIVE)
            % ======================================================
            l_DE_dot = J_eval' * v;
            D_KV     = -this.D * (J_eval * l_DE_dot);

            % External generalized force (without friction)
            F_ext = J_eval*u_eval - G_eval + D_KV;

            % ======================================================
            % PER-BODY FRICTION DEPENDING ON DISCRETE MODE
            % ======================================================
            F_coulomb = zeros(2,1);
            for i = 1:2
                if s(i) == 1
                    % --------------------------------------------------
                    % SLIP REGIME: kinetic RegCoulomb
                    % mu_eff smoothly interpolates mu_c_fwd → mu_s_fwd
                    % near vx=0 to avoid impulsive force at mode switch
                    % --------------------------------------------------
                    vx     = v(i);
                    trans  = 1 - tanh(alpha * vx^2);
                    mu_eff = mu_c_fwd + (mu_s_fwd - mu_c_fwd) * trans;
                    F_coulomb(i) = -this.Fn(i) * mu_eff * tanh(beta_s * vx);
                else
                    % --------------------------------------------------
                    % STICK REGIME: static friction balances F_ext exactly
                    % clamped to maximum static force ±Fn*mu_s_fwd
                    % → net acceleration is zero while in stick
                    % --------------------------------------------------
                    F_static_max  = this.Fn(i) * mu_s_fwd;
                    F_coulomb(i)  = max(-F_static_max, min(F_static_max, -F_ext(i)));
                end
            end

            % ======================================================
            % FINAL ACCELERATION
            % ======================================================
            acc = this.M \ (F_ext + F_coulomb);
        end

        % To define the data of the system, we implement 
        % the abstract functions from HybridSystem.m

        function qdot = flowMap(this, q, t, j)
            % Extract state variables
            x1 = q(1); x2 = q(2); 
            x1_dot = q(3); x2_dot = q(4); 
            s_1 = q(5); s_2 = q(6);

            s_matrix = diag([s_1, s_2]);
            x_dot    = [x1_dot; x2_dot];
            s        = [s_1; s_2];

            pos_dot = s_matrix * x_dot;

            % ======================================================
            % USE SHARED DYNAMICS (NO DUPLICATION)
            % ======================================================
            acc = this.computeDynamics(x1, x2, x_dot, s, t);

            vel_dot = s_matrix * acc;

            % No dynamics on discrete states
            s_dot = zeros(2,1);

            qdot = [pos_dot; vel_dot; s_dot];
        end

        function qplus = jumpMap(this, q, t)
            % Extract state
            x1 = q(1); x2 = q(2); 
            x1_dot = q(3); x2_dot = q(4); 
            s_1 = q(5); s_2 = q(6);

            qplus = q;
            v     = [x1_dot; x2_dot];
            s     = [s_1; s_2];

            % ======================================================
            % SAME PHYSICS AS FLOW (CRITICAL FOR HYBRID CONSISTENCY)
            % ======================================================
            acc = this.computeDynamics(x1, x2, v, s, t);

            f1 = acc(1);
            f2 = acc(2);

            v_th = 1e-3;

            % SLIP→STICK: body moving backward and dynamics cannot reverse it
            % STICK→SLIP: net force exceeds static friction limit (acc ~= 0)
            fr_jump = (x1_dot <= -v_th && f1 <= 0 && s_1 == 1) || ...
                      (f1 >= 0 && s_1 == 0);

            rr_jump = (x2_dot <= -v_th && f2 <= 0 && s_2 == 1) || ...
                      (f2 >= 0 && s_2 == 0);

            if(fr_jump)
                qplus(5) = 1 - s_1;
                qplus(3) = 0;
            end

            if(rr_jump)
                qplus(6) = 1 - s_2;
                qplus(4) = 0;
            end
        end

        function inC = flowSetIndicator(this, q, t)
            % Flow set is the complement of jump set
            inC = not(this.jumpSetIndicator(q, t));
        end
        
        function inD = jumpSetIndicator(this, q, t)
            % Extract state
            x1 = q(1); x2 = q(2); 
            x1_dot = q(3); x2_dot = q(4); 
            s_1 = q(5); s_2 = q(6);

            v   = [x1_dot; x2_dot];
            s   = [s_1; s_2];

            % ======================================================
            % SAME DYNAMICS AS FLOW (REQUIRED)
            % ======================================================
            acc = this.computeDynamics(x1, x2, v, s, t);

            f1 = acc(1);
            f2 = acc(2);

            v_th = 1e-3;

            fr_jump = (x1_dot <= -v_th && f1 <= 0 && s_1 == 1) || ...
                      (f1 >= 0 && s_1 == 0);

            rr_jump = (x2_dot <= -v_th && f2 <= 0 && s_2 == 1) || ...
                      (f2 >= 0 && s_2 == 0);

            inD = fr_jump || rr_jump;
        end

        % ==========================================================
        % INITIALIZATION HELPER (CALL AFTER SETTING M)
        % ==========================================================
        function this = init(this)
            % Precompute normal forces once (performance optimization)
            g = 9.806;
            this.Fn = [this.M(1,1); this.M(2,2)] * g;
        end

    end
end