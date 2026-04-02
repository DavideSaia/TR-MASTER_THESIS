function [t,u] = input_sig(f, amp, tend)
    ts = 1e-6;          % fixed sampling time
    T  = 1/f;
    
    t  = (0:ts:tend).';
    
    phi0 = mod(t, T);
    phi1 = mod(t + T/2, T);
    
    s0 = amp * (phi0 < T/2);
    s1 = amp * (phi1 < T/2);
    
    u = [s0, s1, s1, s0];
    
    % simple plot
    % figure;
    % plot(t, u(:,1), 'b-', t, u(:,2), 'r-', t, u(:,3), 'g--', t, u(:,4), 'k--', 'LineWidth', 2);
    % xlabel('Time (s)');
    % ylabel('Amplitude');
    % title('Input Square Signals');
    % legend('u1','u2','u3','u4');
    % grid on;
end