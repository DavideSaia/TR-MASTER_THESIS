%Tensegrity robot non linear 6DOF implementation 
clear 
clc
close all


%-------------LOAD THE PARAMETERS OF DE------------------
load("params_ws.mat");

%------------SYMBOLIC POTENTIAL ENERGY------------------- 
syms alpha1 alpha2 x1 y1 x2 y2 real 
syms vDE1 vDE2 vDE3 vDE4 real
syms x1p y1p alpha1p x2p y2p alpha2p real positive
syms C1 C2 C3 real
% syms mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y mu_c_y ...
%      mu_s_rot mu_c_rot ...
%      alpha beta d_visc_base

syms mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y_right mu_c_y_right ...
     mu_s_y_left mu_c_y_left mu_s_rot_cw mu_c_rot_cw mu_s_rot_ccw mu_c_rot_ccw ...
     alpha beta d_visc_base

syms d_KV_base d_KV2 d_KV_exp real 
syms omega real 

%Compute point 
[p,d,c] = tensegrity_robot_kinematics_CAD(x1,y1,alpha1,x2,y2,alpha2);
%State Vector 
q = [x1;y1;alpha1;x2;y2;alpha2];
%Lenght of DE 
l_DE = [spring_displacement(p,d)];
% C parameters 
% C_i = [C1,C2,C3]; %symbolic params
% C_i = [19.45,0.1,0.12]*1e4; %experimental values 0.1 Hz
% C_i = [19.45+(19.45*0.75),0.1+(0.1*0.75),0.12+(0.12*0.75)]*1e4; %experimental values 0.1 Hz + 10%
% C_i = [19,-2.5,1.5]*1e4; %experimental values Gio
% C_i = [3.8,0.42,-0.52]*1e5; % resonance 37.5 Hz


C_i =[3.6174, 0.4328,-0.5692]*1e5; % best new model  
C = repmat(C_i,6,1);


L1 = 23.5*1e-3; %m
L2 = 77.7*1e-3; %m
L3 = 0.05*1e-3; %m
%Number of actuators 
m=4;

%Potential energy 
V_DE= 0;
for i = 1:m
    s_i = ( l_DE(i)^2 ) / ( L1^2 ) + (2*L1 / l_DE(i)) - 3;  
    for j = 1:3
        if m==2 || m==3  
            V_DE = V_DE + 3*2 * L1 * L2 * L3 * C(i,j) * ( s_i ^ j );
        else
            V_DE = V_DE + 2 * L1 * L2 * L3 * C(i,j) * ( s_i ^ j );
        end
    end
end

%Compute the jacobian of V_DE (jacobiano forze potenziali)
G = jacobian(V_DE,q);
G = reshape(G,[6 1]);


%% -------------------MOMENT OF INERTIA-----------------
% Mass of the system 
M1 = 0.03997; %kg
M2 = 0.04486; %kg
M3 = 0.03; %kg
M_front=M1+M3;

%Moment of inertia of the rigid bodies 
I_front = 89.414*1e-6; %kg*m^2
I_back = 85.228*1e-6; %kg*m^2
r1 = 17.5*1e-3; %radius of extern circle
r2 = 7.5*1e-3; %radius of intern circle 
I_cilinder = 0.5*M3*((r1^2)+(r2^2)) + M3*(norm(p(1)-c(1))^2);
I_front_tot = I_front + I_cilinder;



%Matrix mass & moment of inertia generalized  
Z1 = [M_front 0 0; 0 M_front 0 ; 0 0 I_front_tot];
Z2 = [M2 0 0; 0 M2 0 ; 0 0 I_back];
%Matrix M generalized 
M = [Z1, zeros(3,3); zeros(3,3), Z2];

%% ------------------COMPUTE INPUT--------------------
%Actuation Jacobian
J_x1 = reshape(jacobian(l_DE(1),q),[6,1]); 
J_x2 = reshape(jacobian(l_DE(2),q),[6,1]); 
J_x3 = reshape(jacobian(l_DE(3),q),[6,1]); 
J_x4 = reshape(jacobian(l_DE(4),q),[6,1]); 
J_att = [J_x1  J_x2 J_x3 J_x4]; 


% Actuation forces 
alpha_e=params.alpha_e1(1)*params.eta_b(1); eps_z=8.85e-12; eps_r=2.8;%from params.mat

%Applied voltage
%Beta = (L2/L3)*alpha_e*eps_z*eps_r; %F*m^-1
Beta = 2.46*1e-8; %F*m^-1 article values 

%Voltage vector
v_DE = [vDE1;vDE2;vDE3;vDE4];
%Input vector
u = Beta.*[vDE1^2;3*(vDE2^2);3*(vDE3^2);vDE4^2]; 

%% ================ PUNTO DI EQUILIBRIO CON FSOLVE ========================
fprintf('=== Calcolo punto di equilibrio (fsolve) ===\n');
q0 = [-0.001615,0,0,-0.049419,0,0]; %initial guess 
%------Plot guess configuration---------
% [p_test,d_test,c_test] = tensegrity_robot_kinematics_CAD(q0(1),q0(2),q0(3),q0(4),q0(5),q0(6));
% plot_tensegrity_robot(p_test,d_test,c_test)
%------Compute equilibrium------------
q_eq = compute_equilibrium_6DOF(C, L1, L2, L3,q0);

%% ================ ANALISI MODALE 6DOF =======================
[omega_n, freq_Hz, Phi, gains, phases] = modal_analysis_tensegrity_6DOF(q, G, M, J_att, q_eq);

% fprintf('\n=== Analisi Modale ===\n');
% [p_s,d_s,~] = tensegrity_robot_kinematics_CAD(q_eq(1),q_eq(2),q_eq(3),q_eq(4),q_eq(5),q_eq(6));
% %Lenght of DE 
% l_DE = [spring_displacement(p_s,d_s)];
% %G at equilibrium
% G_eq = double(subs(G,q,q_eq'));
% %System linearization into the equilibrum point 
% K = jacobian(G,q);
% K = double(subs(K,q,q_eq'));
% %Matrix M generalized 
% M = double(subs(M,alpha1,0));
% % Calculate the natural frequencies from the eigenvalues
% [phi,D] = eig(inv(M)*K);
% omega = sqrt(diag(D));
% [omega_sort,idx] = sort(omega,'ascend');
% modalFrequencies = omega_sort./(2*pi);
% disp('Modal Frequencies (Hz):');
% disp(modalFrequencies);
% % Display the modal eigenvectors
% phi_sort = phi(:,idx);
% disp("Modal eigenvector:")
% disp(phi_sort);

%% ================== DEFINITION OF SYSTEM DYNAMICS KV 6 DOF=======================
% %Generalized speed 
% q_p = [x1p; y1p; alpha1p; x2p; y2p; alpha2p];
% %Symbolic friction 
% mu = [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y mu_c_y ...
%      mu_s_rot mu_c_rot ...
%      alpha beta d_visc_base];
% %Damping DE
% d_KV = d_KV_base;
% %Generalize acceleration
% q_pp = system_dynamics_KV_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu, d_KV);


%% ================= BLOCCO MATLAB FUNCTION KV 6 DOF============================
% open("tensegrity_robot_6DOF.slx");
% matlabFunctionBlock("tensegrity_robot_6DOF/robot_dynamics", q_pp, ...
%                     "Vars", {q, q_p, v_DE,C,mu,d_KV});

%% ================= PARAMETERS IDENTIFICATION 6 DOF==========================
%---- fixed params ----- 
% q0 = q_eq;
% V_max = 0.1107; %N
% omega = 37.5; %Hz

% ---- best params ----
% mu_s_x_fwd = 1.6248;
% mu_c_x_fwd = 0.053162;
% mu_s_x_bwd = 3.0929;
% mu_c_x_bwd = 0.06911;
% mu_s_rot   = 0.35;
% mu_c_rot   = 0.04144;
% mu_s_y     = 2.7847;  
% mu_c_y     = 0.25024;
% alpha       = 8112.9;
% beta        = 23.677;
% d_KV_base   = 0.056478;
% d_visc_base = 0.00500;

%------- frequency sweep ------
% mu_params = [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y mu_c_y ...
%      mu_s_rot mu_c_rot ...
%      alpha beta d_visc_base]';
% 
% f_vec    = [15 20 25 30 35 37.5 40 45 50 55 60]; %frequency vector
% Tsim = 10; %end time
% t_regime = 2; 
% V_max = 0.1107; % u_max/2
% d_KV_vec = [d_KV_base,0]; % kelvin-voigt 
% q0 = q_eq'; % starting point 
% run_frequency_sweep_update_6DOF(mu_params', d_KV_vec, C, q0, f_vec, Tsim, V_max, t_regime)

% ----- optimization ------ 
% optimize_tensegrity_KV_6DOF_multistage();


%% ================== DEFINITION OF SYSTEM DYNAMICS MODAL ANALYSIS 6 DOF=======================
% %Generalized speed 
% q_p = [x1p; y1p; alpha1p; x2p; y2p; alpha2p];
% %Symbolic friction 
% mu = [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y_right mu_c_y_right ...
%      mu_s_y_left mu_c_y_left mu_s_rot_cw mu_c_rot_cw mu_s_rot_ccw mu_c_rot_ccw ...
%      alpha beta d_visc_base];
% %Damping DE
% d_KV = d_KV_base;
% %Generalize acceleration
% q_pp = system_dynamics_modal_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu, d_KV_base);

%% ================= BLOCCO MATLAB FUNCTION MODAL ANALYSIS 6 DOF============================
% open("tensegrity_modal_6DOF.slx");
% matlabFunctionBlock("tensegrity_modal_6DOF/robot_dynamics", q_pp, ...
%                     "Vars", {q, q_p, v_DE,C,mu,d_KV});



%% =========== TEST MODAL ACTUATION ==============
%---- fixed parameters -----
q0 = q_eq;
V_max = 0.1107; %N
%----- new version modal actuation analysis ----------
mu_s_x_fwd       = 0.01;
mu_c_x_fwd       = 0.01;
mu_s_x_bwd       = 10.0000;
mu_c_x_bwd       = 10.0000;
mu_s_y_right     = 10.0000;
mu_c_y_right     = 10.000;
mu_s_y_left      = 10.0000;
mu_c_y_left      = 10.0000;
mu_s_rot_cw      = 10.0;
mu_c_rot_cw      = 10.0;
mu_s_rot_ccw     = 10.0;
mu_c_rot_ccw     = 10.0;
% alpha            = 1.0;
% beta            = 0.1;
% d_visc_base      = 0.01;
d_KV_base   = 0.056478;

alpha       = 8112.9000;
beta        = 23.6770;
d_visc_base  = 0.00500;
%--- friction vector ------ 
mu_params = [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y_right mu_c_y_right ...
     mu_s_y_left mu_c_y_left mu_s_rot_cw mu_c_rot_cw mu_s_rot_ccw mu_c_rot_ccw ...
     alpha beta d_visc_base]';

%---- select frequency ---- 
k = 5; % 4:1st mode, 5:2nd mode, 6:3d mode , >6 non mode 

% ---- automati test modal actuation ----- 
results = test_modal_actuation_update(gains, phases, omega_n,kList=k);

%--- old version [less mu params]---- 
% 
% %---- x fwd -------
% mu_s_x_fwd = 0.1;
% mu_c_x_fwd = 0.01;
% %---- x bwd ------
% mu_s_x_bwd = 1;
% mu_c_x_bwd = 0.1;
% 
% % ----- alpha rot ---- 
% mu_s_rot   = 0.1;
% mu_c_rot   = 0.01;
% % ----- y-axis ----- 
% mu_s_y     = 10;  
% mu_c_y     = 1;
% 
% %--- fixed params ---- 
% alpha       = 8112.9;
% beta        = 23.677;
% d_KV_base   = 0;
% d_visc_base = 0;
% % ----- friction vector -----
% mu_params = [mu_s_x_fwd mu_c_x_fwd mu_s_x_bwd mu_c_x_bwd mu_s_y mu_c_y ...
%      mu_s_rot mu_c_rot ...
%      alpha beta d_visc_base]';
% 
% %---- select the frequency ---- 
% k = 5; % 4:1st mode, 5:2nd mode, 6:3d mode 
% results = test_modal_actuation(gains, phases, omega_n);


%% ======= DATA EXTRACTION AND BETTER VISUALIZATION ===== 
% figPath = ".fig\exp_vs_results_6dof_v12.fig";
% extract_and_plot_with_nrmse(figPath)