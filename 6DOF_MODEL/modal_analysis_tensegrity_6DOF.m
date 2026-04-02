function [omega_n, freq_Hz, Phi, gains, phases] = modal_analysis_tensegrity_6DOF(q_sym, G_sym, M_sym, J_att, q_eq)
% MODAL_ANALYSIS_TENSEGRITY  Analisi modale e parametri di attuazione sinusoidale
%                             per robot tensegrity 6DOF con 4 attuatori DE.
%
% =========================================================================
% INPUT:
%   q_sym  [6×1 sym]     : vettore simbolico coordinate generalizzate
%                          [x1; y1; alpha1; x2; y2; alpha2]
%   G_sym  [6×1 sym]     : gradiente energia potenziale (simbolico)
%   M_sym  [6×6 sym]     : matrice di massa generalizzata (simbolica)
%   J_att  [6×4 sym/dbl] : Jacobiano di attuazione (può essere simbolico O già numerico)
%   q_eq   [6×1 dbl]     : punto di equilibrio
%
% =========================================================================
% OUTPUT:
%   omega_n  [6×1 dbl]  : frequenze naturali [rad/s], ordinate in ascesa
%   freq_Hz  [6×1 dbl]  : frequenze naturali [Hz],    ordinate in ascesa
%   Phi      [6×6 dbl]  : matrice modale mass-normalizzata
%                         colonna r = autovettore modo r
%   gains    [4×6 dbl]  : gain DE per ogni modo, normalizzati in [0,1]
%                         gains(:,r) = [g_DE1; g_DE2; g_DE3; g_DE4] per modo r
%   phases   [4×6 dbl]  : fasi DE per ogni modo [rad]
%                         0 = componente positiva, pi = componente negativa
%
% =========================================================================
% UTILIZZO:
%   [omega_n, freq_Hz, Phi, gains, phases] = ...
%       modal_analysis_tensegrity_6DOF(q, G, M, J_att, q_eq);
%
%   % Segnale sinusoidale per il modo r, attuatore i, al tempo t:
%   %   u_i(t) = F_amp * gains(i,r) * sin(omega_n(r)*t + phases(i,r))
%   %
%   % Esempio: modo 3, F_amp = 0.5 N, vettore temporale
%   %   r   = 3;
%   %   t   = linspace(0, 3/freq_Hz(r), 1000);
%   %   U   = F_amp .* gains(:,r) .* sin(omega_n(r).*t + phases(:,r));
%   %   % U è [4×N]: riga i = segnale per DE_i
%
% =========================================================================

    %% ------------------------------------------------------------------
    %  STEP 1 – Valutazione numerica all'equilibrio
    % ------------------------------------------------------------------
    % Tutte le quantità simboliche vengono valutate sostituendo
    % q_sym = q_eq, ottenendo le matrici numeriche usate nell'analisi.

    % Matrice di rigidezza K = dG/dq |_{q_eq}
    % K è il Jacobiano (6×6) del gradiente dell'energia potenziale:
    % linearizza le forze di richiamo attorno all'equilibrio.
    K_sym = jacobian(G_sym, q_sym);
    K     = double(subs(K_sym, q_sym, q_eq(:)));

    % Matrice di massa numerica all'equilibrio
    M_num = double(subs(M_sym, q_sym, q_eq(:)));

    % === MODIFICA AGGIUNTA PER RISOLVERE L'ERRORE "Conversion to logical from sym" ===
    % J_att può arrivare simbolico dal main (Jacobiano di attuazione tipicamente simbolico).
    % Lo forziamo a double valutandolo in q_eq (compatibile sia con input sym che dbl).
    % Questo è l'unico punto che causava J_modal_r simbolico → if norm(...) falliva.
    J_att = double(subs(sym(J_att), q_sym, q_eq(:)));
    % =========================================================================

    % Controllo positività di M (debug)
    [~, flag] = chol(M_num);
    if flag ~= 0
        warning('modal_analysis:MNotPD', ...
            ['M non è definita positiva nel punto di equilibrio fornito. ' ...
             'Verificare q_eq e il modello dinamico.']);
    end

    %% ------------------------------------------------------------------
    %  STEP 2 – Problema agli autovalori generalizzato  K*phi = omega^2*M*phi
    % ------------------------------------------------------------------
    % Forma generalizzata (più stabile numericamente di eig(M\K)):
    % sfrutta la simmetria di K e M, evita l'inversione esplicita di M.
    %
    % Autovalori  lambda = omega^2  [rad^2/s^2]
    % Autovettori phi = forme modali (deformazioni dei corpi al modo r)

    [phi_raw, D] = eig(K, M_num);

    % Clamp a 0: piccoli valori negativi (es. -1e-14) si hanno per modi
    % di corpo rigido a causa di errori numerici in virgola mobile.
    omega_sq  = real(diag(D));
    omega_n_r = sqrt(max(omega_sq, 0));     % [rad/s]

    % Ordinamento per frequenza crescente
    [omega_sort, idx] = sort(omega_n_r, 'ascend');
    phi_sort  = real(phi_raw(:, idx));
    freq_sort = omega_sort / (2*pi);
    n_modes   = length(omega_sort);

    %% ------------------------------------------------------------------
    %  STEP 3 – Normalizzazione mass-normalized
    % ------------------------------------------------------------------
    % Condizione:  phi_r^T * M * phi_r = 1  per ogni modo r.
    %
    % Perché è importante:
    %   - rende la base modale ortonormale rispetto a M
    %   - le coordinate modali hanno unità fisiche consistenti
    %   - elimina l'arbitrarietà di scala degli autovettori

    for r = 1:n_modes
        nm = sqrt(phi_sort(:,r)' * M_num * phi_sort(:,r));
        if nm > eps
            phi_sort(:,r) = phi_sort(:,r) / nm;
        end
    end

    %% ------------------------------------------------------------------
    %  STEP 4 – Proiezione modale e calcolo gain / fasi
    % ------------------------------------------------------------------
    % Per ogni modo r si calcola la distribuzione ottimale di forza
    % tra i 4 attuatori DE per eccitarlo selettivamente.
    %
    % (a) Proiezione modale nello spazio DE:
    %       J_modal_r = J_att^T * phi_r     [4×1]
    %     Risponde a: "di quanto varia l'allungamento di ciascun DE
    %     se il sistema oscilla nella forma del modo r?"
    %
    % (b) Pseudoinversa (soluzione di norma minima):
    %       u_vec = J_modal_r / (J_modal_r^T * J_modal_r)   [4×1]
    %     È la soluzione rank-1 esplicita di:
    %       J_modal_r^T * u = 1   (eccita il modo con forza unitaria)
    %     minimizzando ||u||^2 tra i 4 attuatori.
    %
    % (c) Gain = |u_vec|, normalizzato in [0,1] con max = 1.
    %     Fase = 0 se u_vec(i) >= 0  (in fase con sin)
    %            pi se u_vec(i) <  0  (in controfase, equivalente a segno -)
    %
    % Il segnale risultante è:
    %   u_i(t) = F_amp * gains(i,r) * sin(omega_n(r)*t + phases(i,r))

    tol_modal = 1e-8;   % soglia attuabilità: norm(J_modal) < tol → modo non eccitabile

    gains  = zeros(4, n_modes);
    phases = zeros(4, n_modes);

    for r = 1:n_modes

        phi_r = phi_sort(:, r);             % [6×1]

        % (a) Proiezione modale
        J_modal_r = J_att' * phi_r;         % [4×1] ← ORA SEMPRE DOUBLE grazie alla conversione in STEP 1

        % Se la proiezione è nulla il modo non è cinematicamente
        % connesso ai DE (es. traslazione pura non vincolata alle molle)
        if norm(J_modal_r) < tol_modal
            continue;   % gains e phases restano zero per questo modo
        end

        % (b) Pseudoinversa rank-1
        u_vec = J_modal_r / (J_modal_r' * J_modal_r);   % [4×1]

        % (c) Gain normalizzato
        g = abs(u_vec);
        g_max = max(g);
        if g_max > eps
            g = g / g_max;
        end
        gains(:, r) = g;

        % (d) Fase
        for i = 1:4
            if u_vec(i) < 0
                phases(i, r) = pi;
            end
        end

    end

    %% ------------------------------------------------------------------
    %  STEP 5 – Assegnazione output
    % ------------------------------------------------------------------
    omega_n = omega_sort;   % [6×1] rad/s
    freq_Hz = freq_sort;    % [6×1] Hz
    Phi     = phi_sort;     % [6×6] mass-normalized

    %% ------------------------------------------------------------------
    %  STEP 6 – Report a console (TABELLE PIÙ LEGGIBILI E ORDINATE)
    % ------------------------------------------------------------------
    fprintf('\n=================================================================\n');
    fprintf('               ANALISI MODALE – Robot Tensegrity 6DOF\n');
    fprintf('=================================================================\n\n');

    % ====================== TABELLA 1: RIEPILOGO MODI ======================
    fprintf('  RIEPILOGO MODI\n');
    fprintf('  ┌──────┬─────────────────┬────────────┬───────────┐\n');
    fprintf('  │ Modo │ omega_n [rad/s] │ f_n [Hz]   │ Attuabile │\n');
    fprintf('  ├──────┼─────────────────┼────────────┼───────────┤\n');
    for r = 1:n_modes
        if omega_sort(r) < 1e-6
            tag = 'corpo rigido';
        elseif max(gains(:,r)) < eps
            tag = 'NO';
        else
            tag = 'SI';
        end
        fprintf('  │ %4d │   %11.4f   │  %9.4f  │   %7s   │\n', ...
                r, omega_sort(r), freq_sort(r), tag);
    end
    fprintf('  └──────┴─────────────────┴────────────┴───────────┘\n\n');

    % ====================== TABELLA 2: AUTOVETTORI PHI ======================
    fprintf('  AUTOVETTORI PHI (mass-normalizzati)\n');
    fprintf('  DOF \\ Modo');
    for r = 1:n_modes
        fprintf('     Modo%-2d', r);
    end
    fprintf('\n');
    fprintf('  ────────────────────────────────\n');
    dof_labels = {'x1','y1','α1','x2','y2','α2'};
    for k = 1:6
        fprintf('  %-6s', dof_labels{k});
        for r = 1:n_modes
            fprintf('   %+8.4f', Phi(k,r));
        end
        fprintf('\n');
    end
    fprintf('\n');

    % ====================== TABELLA 3: GAIN DE ======================
    fprintf('  GAIN DE [0–1] per ogni modo (normalizzati)\n');
    fprintf('  DE \\ Modo');
    for r = 1:n_modes
        fprintf('    Modo%-2d', r);
    end
    fprintf('\n');
    fprintf('  ────────────────────────────────\n');
    for i = 1:4
        fprintf('  DE_%d   ', i);
        for r = 1:n_modes
            fprintf('   %7.4f', gains(i,r));
        end
        fprintf('\n');
    end
    fprintf('\n');

    % ====================== TABELLA 4: FASI DE ======================
    fprintf('  FASI DE [°] per ogni modo\n');
    fprintf('  DE \\ Modo');
    for r = 1:n_modes
        fprintf('    Modo%-2d', r);
    end
    fprintf('\n');
    fprintf('  ────────────────────────────────\n');
    for i = 1:4
        fprintf('  DE_%d   ', i);
        for r = 1:n_modes
            fprintf('   %7.1f', rad2deg(phases(i,r)));
        end
        fprintf('\n');
    end

    fprintf('\n=================================================================\n');
    fprintf('  Fine analisi modale – pronto per simulazione sinusoidale\n');
    fprintf('=================================================================\n\n');

end