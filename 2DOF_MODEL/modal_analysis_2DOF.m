%Tensegrity robot - MODAL ANALYSIS 2DOF (solo x1, x2)
% Semplificazione: y1=y2=0, alpha1=alpha2=0
% Punto di equilibrio calcolato con fsolve tramite compute_equilibrium_2DOF
clear
clc
close all

%-------------LOAD THE PARAMETERS DE------------------
load("params_ws.mat");

%------------SYMBOLIC POTENTIAL ENERGY------------------- 
syms x1 x2 real
syms x1p x2p real positive
syms C1 C2 C3 real
syms vDE1 vDE2 vDE3 vDE4 real
% syms mu_forward mu_backward beta
syms d_KV_base d_KV2
syms mu_s_f mu_c_f mu_s_b mu_c_b alpha beta
syms omega

%Compute points (versione 2DOF)
[p, d, c] = tensegrity_robot_kinematics_CAD_2DOF(x1, x2);

%State Vector 2DOF
q = [x1; x2];

%Lunghezze DE (simboliche)
l_DE = spring_displacement_2DOF(p, d);

%C parameters
% C =[3.4603    0.4302   -0.5562]*1e5; % resonance 38Hz
% C =[3.6651    0.4082   -0.5555]*1e5; % resonance 39Hz
% C =[3.6945    0.4189   -0.5416]*1e5; % resonance 39.2Hz
% C=[3.7039    0.4193   -0.5411]*1e5; % resonance 39.25Hz

% C =[3.7165    0.4169   -0.5472]*1e5; % resonance 39.3Hz optimal for CAD


% C =[3.3677*1.0670, 0.4328,-0.5692]*1e5; % best new model   
C =[3.6174, 0.4328,-0.5692]*1e5; % best new model   

% C =[3.7532    0.4179   -0.5385]*1e5; % resonance 39.5Hz
% C = [3.8, 0.42, -0.52]*1e5;  % resonance 39.92 Hz
% C =[3.8381    0.4320   -0.5134]*1e5; %resonance 40Hz
% C =[4.0382    0.4319   -0.5063]*1e5; %resonance 41Hz
% C =[4.1310    0.4449   -0.4971]*1e5; %resonance 41.5Hz
% C = [4.3445    0.4339   -0.4872]*1e5; %resonance 42.5Hz
% C =[4.4502    0.4318   -0.4781]*1e5; %resonance 43Hz
% C =[4.4601    0.4327   -0.4769]*1e5; %resonance 43.05Hz
% C= [4.4647    0.4336   -0.4759]*1e5; %resonance 43.075Hz
% C =[4.4700    0.4336   -0.4756]*1e5; %resonance 43.1Hz
% C =[4.4800    0.4346   -0.4749]*1e5; %resonance 43.15Hz
% C =[4.5019    0.4333   -0.4735]*1e5; %resonance 43.25Hz
% C =[4.5519    0.4380   -0.4679]*1e5; %resonance 43.5Hz
% C =[4.6498    0.4519   -0.4560]*1e5; %resonance 44Hz
% C =[4.8680    0.4507   -0.4377]*1e5; %resonance 45Hz
% C =[5.1984    0.4559   -0.4011]*1e5; %resonance 46.5Hz
% C =[5.3125    0.4543   -0.3862]*1e5; %resonance 47Hz
% C =[5.5531    0.4443   -0.3779]*1e5; %resonance 48Hz
% C =[6.0198    0.4593   -0.3229]*1e5; %resonance 50Hz
% C =[7.3002    0.4604   -0.2067]*1e5; %resonance 55Hz
% C = [8.6816    0.4978   -0.0826]*1e5; %resonance 60Hz
% C =[3.3677, 0.4328,-0.5692]*1e5; % resonance 37.5 Hz   
% C = [C1,C2,C3]; %symbolic params

 
L1 = 23.5*1e-3;   %m
L2 = 77.7*1e-3;   %m
L3 = 0.05*1e-3;   %m

%Numero attuatori
m = 4;

%Energia potenziale simbolica
V_DE= 0;
for i = 1:m
    s_i = ( l_DE(i)^2 ) / ( L1^2 ) + (2*L1 / l_DE(i)) - 3;  
    for j = 1:3
        if m==2 || m==3  
            V_DE = V_DE + 3*2 * L1 * L2 * L3 * C(:,j) * ( s_i ^ j );
        else
            V_DE = V_DE + 2 * L1 * L2 * L3 * C(:,j) * ( s_i ^ j );
        end
    end
end

%Jacobiano forze potenziali rispetto a q=[x1;x2] (simbolico)
G = jacobian(V_DE, q);
G = reshape(G, [2 1]);

%% -------------------MASSA GENERALIZZATA 2DOF-----------------
M1      = 0.03997;  %kg
M2      = 0.04486;  %kg
M3      = 0.03;     %kg
M_front = M1 + M3;

% Matrice di massa 2DOF: solo traslazioni lungo x
M_mat = [M_front,  0;
         0,        M2];
%% ------------------COMPUTE INPUT 2DOF--------------------
%Actuation Jacobian (2DOF: q=[x1;x2] => reshape [2,1])
J_x1 = reshape(jacobian(l_DE(1),q),[2,1]);
J_x2 = reshape(jacobian(l_DE(2),q),[2,1]);
J_x3 = reshape(jacobian(l_DE(3),q),[2,1]);
J_x4 = reshape(jacobian(l_DE(4),q),[2,1]);
J_att = [J_x1  J_x2  J_x3  J_x4];  % [2x4]

% Applied voltage
% Beta = 2.46*10*1e-8; %F*m^-1 article values
Beta = 2.46*1e-8; %F*m^-1 article values

% Voltage vector
v_DE = [vDE1; vDE2; vDE3; vDE4];

% Input vector [4x1]
u = Beta .* [vDE1^2; 3*(vDE2^2); 3*(vDE3^2); vDE4^2];


%% ================ PUNTO DI EQUILIBRIO CON FSOLVE ========================
fprintf('=== Calcolo punto di equilibrio (fsolve) ===\n');
q_eq = compute_equilibrium_2DOF(C, L1, L2, L3);

%% ================ ANALISI MODALE 2DOF =======================
fprintf('\n=== Analisi Modale ===\n');

%G all'equilibrio
G_eq = double(subs(G, q, q_eq));
fprintf('G all equilibrio:\n'); disp(G_eq);

%Matrice di rigidezza K = d(G)/dq valutata all'equilibrio
K = jacobian(G, q);
K = double(subs(K, q, q_eq));
fprintf('Matrice di rigidezza K:\n'); disp(K);

fprintf('Matrice di massa M:\n'); disp(M_mat);

%Problema agli autovalori: M*q_pp + K*q = 0  =>  eig(inv(M)*K) = omega^2
[phi, D] = eig(inv(M_mat) * K);
omega = sqrt(diag(D));

%Ordinamento per frequenza crescente
[omega_sort, idx] = sort(real(omega), 'ascend');
modalFrequencies   = omega_sort / (2*pi);

fprintf('Frequenze Modali (Hz):\n');
disp(modalFrequencies);

phi_sort = phi(:, idx);
fprintf('Autovettori Modali:\n');
disp(phi_sort);



%% ================== DEFINITION OF SYSTEM DYNAMICS CAD 2 DOF=======================
% %Generalized speed 
% q_p = [x1p; x2p];
% %Symbolic friction 
% mu = [mu_forward, mu_backward, beta];
% %Generalize acceleration
% q_pp = system_dynamics_update_2DOF(q_p, u, M_front, M2, J_att, G, M_mat, mu);



%% ================== DEFINITION OF SYSTEM DYNAMICS KV 2 DOF=======================
% %Generalized speed 
% q_p = [x1p; x2p];
% %Symbolic friction 
% mu = [mu_s_f mu_c_f mu_s_b mu_c_b alpha beta];
% %Dissipation DE
% d_KV = [d_KV_base, d_KV2];
% %Generalize acceleration
% q_pp = system_dynamics_KV_2DOF(q_p, u, M_front, M2, J_att, G, M_mat, mu, d_KV,omega);


%% ================== DEFINITION OF SYSTEM DYNAMICS SHIFT 2 DOF=======================
% %Generalized speed 
% q_p = [x1p; y1p];
% %Symbolic friction 
% mu = [mu_forward_1, mu_backward_1,mu_forward_2, mu_backward_2, beta];
% %Generalize acceleration
% q_pp = system_dynamics_shift_2DOF(q_p, u, M_front, M2, J_att, G, M_mat, mu);

%% ================= BLOCCO MATLAB FUNCTION CAD============================
% open("tensegrity_robot_CAD_2DOF.slx");
% matlabFunctionBlock("tensegrity_robot_CAD_2DOF/robot_dynamics", q_pp, ...
%                     "Vars", {q, q_p, v_DE,C,mu});


%% ================= BLOCCO MATLAB FUNCTION KV 2 DOF============================
% open("tensegrity_robot_shift_2DOF.slx");
% matlabFunctionBlock("tensegrity_robot_shift_2DOF/robot_dynamics", q_pp, ...
%                     "Vars", {q, q_p, v_DE,C,mu,d_KV,omega});


%% ================ SIMULATION DYNAMIC SYSTEM =============================
% mu  = [2.9938, 10, 1.1697];
% mu  = [2.65, 10, 1];
% mu  = [2.5,12,0.63246];
% mu  = [10,45,5];
% q0  = [0; -0.051];
% q0 = q_eq;
% [p, d, c] = tensegrity_robot_kinematics_CAD_2DOF(0, -0.051);
% plot_tensegrity_robot_2DOF(p,d,c);
% V_max    = 1.1;
% V_max = 0.11; %N
% omega = 2*pi*37.5;
% tau = 1/(2.5*omega);
% tau = 1/(2*omega);
% f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60];
% f_vec    = [35, 37.5, 40]; %Hz
% mu = [2.4366,10,1.3405]; %best 2DOF
% run_frequency_sweep_2DOF(mu, C, q0, f_vec, 10,V_max, 2);
% f_vec    = 37.5;%Hz
% Tsim = 10;
% t_regime = 2;
% mu  = [6.4,1000,5];
% scale_vec = [30,40,50,60,70,80,90,100,110,120,130,140,150,160,170,180,190,200];
% run_mu_backward_sweep_2DOF(mu, scale_vec, C, q0, f_vec, Tsim, V_max, t_regime)


%% ============ OPTIMIZE FRICTION VALUES =================== 
% optimize_tensegrity_forward_beta_2DOF();
% optimize_tensegrity_friction_FB_2DOF();
% optimize_tensegrity_FB_beta_C_2DOF();
% optimize_tensegrity_KV_2DOF();
% optimize_tensegrity_KV_2DOF_multistage();


%% =========== OPTIMIZE YEOH PARAMS ======================
% target_freq = 47; %Hz
% C_opt = optimize_yeoh_params(L1, L2, L3, target_freq);

%% ============== HYBRID VS DISCONTINUOS ==================
% T_end = 2; 
% u_max = 2.214; %N
% omega = 2*pi*37.5; %default 
% omega_vec = 2*pi*[15 20 25 30 35 37.5 40 45 50 55 60];  % Hz
% % omega_vec = 2*pi*[35 37.5 40];  % Hz
% % omega_vec = 2*pi*37.5;  % Hz
% plot_flag = false;
% % mu  = [0.35,inf,5,6]; 
% mu  = [1.25,5];
% results = simulate_tensegrity_hybrid(T_end, omega_vec, u_max, plot_flag,C);
% % optimize_tensegrity_hybrid_friction();


%% =========== COMPARISON MODEL 2DOF ======================
% mu  = [2.4366,10,1.34];
% compare_models_2DOF(mu, C, q0, f_vec, Tsim, V_max, t_regime, ...
%                               omega_vec, u_max, C, T_end)



%% ======== SIMULATE KV MODEL 2DOF BEST PARAMS===============
alpha = 4774.6;
% mu_params = [1.8189,0.45791,4.9757,1.2469,alpha,21.35];
% mu_params = [2.5,0.75,5.2,1.4,alpha,21.35];
% d_KV_base = 0.01874+(0.000789*2*pi*37.5);
% d_KV_base = 0.01874;
% d_KV2 = 0.000789;
d_KV2 = 0;
% d_KV_vec = [d_KV_base,d_KV2];
omega = 2*pi*37.5;
Tsim = 10;
t_regime = 2;
V_max = 0.1107; %N
q0 = q_eq;
f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60];
% f_vec    = 37.5;
% optimize_tensegrity_KV_2DOF_multistage_update() %optimization 

% sim with best params 
mu_params = [1.9309, 0.74828, 5.2592, 1.7995, 5300, 22];
% mu_params = [0.74828, 0.74828, 1.7995,1.7995, 5300, 22];
d_KV_base = 0.02157;
d_KV_vec = [d_KV_base,d_KV2];
run_frequency_sweep_update_2DOF(mu_params, d_KV_vec, C, q0, f_vec, Tsim, V_max, t_regime)