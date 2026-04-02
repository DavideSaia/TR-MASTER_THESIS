# Tensegrity Robot — 2DOF Locomotion Model

## Overview

This folder contains the **core MATLAB/Simulink codebase** for the modelling, simulation, identification, and analysis of a **2-DOF tensegrity robot** driven by Dielectric Elastomer Actuators (DEAs). The robot consists of two rigid bodies connected by four DEA springs and locomotes on a flat surface through resonant oscillation. The model captures the full nonlinear elastic energy of the DEAs (Yeoh hyperelastic model), regularised Coulomb friction with forward/backward asymmetry (ratchet effect), and frequency-dependent Kelvin-Voigt damping.

The 2-DOF simplification constrains the system to purely horizontal translations (`x1`, `x2`) with no vertical displacement or rotation, which is consistent with the planar locomotion observed experimentally.

---

## Folder Structure

```
📁 (this folder)
├── tensegrity_robot_kinematics_CAD_2DOF.m       # Kinematics — point positions from generalised coordinates
├── spring_displacement_2DOF.m                   # Spring/DE length computation from body points
├── compute_equilibrium_2DOF.m                   # Equilibrium solver (fsolve on dV/dq = 0)
├── modal_analysis_2DOF.m                        # Main script: modal analysis + simulation launcher
├── system_dynamics_KV_2DOF.m                    # Equations of motion (RegCoulomb + Kelvin-Voigt)
├── plot_tensegrity_robot_2DOF.m                 # Static configuration visualiser
├── trajectory_animation_2DOF.m                  # Post-simulation interactive animation
├── run_frequency_sweep_update_2DOF.m            # Frequency sweep simulation vs. experiments
├── optimize_tensegrity_KV_2DOF_multistage_update.m  # Multi-stage Bayesian parameter optimiser
├── optimize_yeoh_params.m                       # Yeoh material parameter optimiser
├── tensegrity_robot_shift_2DOF.slx              # Simulink model (plant + input signal generator)
└── params_ws.mat                                # Workspace parameters (pre-saved MAT file)
```

---

## File Descriptions

### `tensegrity_robot_kinematics_CAD_2DOF.m`

**Purpose:** Forward kinematics — computes the absolute 2D positions of all structural nodes for both rigid bodies given the two generalised coordinates.

**Signature:**
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD_2DOF(x1, x2)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `x1` | Horizontal position of the **front** body centre [m] |
| `x2` | Horizontal position of the **rear** body centre [m] |

**Outputs:**
| Variable | Size | Description |
|----------|------|-------------|
| `p` | `[2×5]` | Absolute coordinates of front-body nodes `p1…p5` |
| `d` | `[2×5]` | Absolute coordinates of rear-body nodes `d1…d5` |
| `c` | `[2×2]` | Centres of both bodies `[c1, c2]` |

The geometry is fully defined by fixed CAD offsets hardcoded inside the function (e.g. `x_p23 = -43.76 mm`, `y_p45 = 37.64 mm`). Rotation matrices are identity (no rotation in 2DOF). This function accepts both numeric and symbolic inputs and is the foundation of all other computations.

---

### `spring_displacement_2DOF.m`

**Purpose:** Computes the current **lengths of the four DEA springs** connecting the front and rear bodies.

**Signature:**
```matlab
x = spring_displacement_2DOF(p_front, d_rear)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `p_front` | Front body node matrix `[2×5]` |
| `d_rear` | Rear body node matrix `[2×5]` |

**Output:** `x` — `[4×1]` vector of spring lengths (Euclidean norm between paired nodes):
- `x(1)` → `P2–D2`
- `x(2)` → `P5–D5`
- `x(3)` → `P4–D4`
- `x(4)` → `P3–D3`

Works identically with numeric and symbolic inputs, so it is called both during symbolic energy formulation (in `modal_analysis_2DOF.m`) and during numerical simulation.

---

### `compute_equilibrium_2DOF.m`

**Purpose:** Finds the **static equilibrium configuration** `q_eq = [x1_eq; x2_eq]` by solving the zero-gradient condition of the DEA potential energy: `G(q) = dV/dq = 0`.

**Signature:**
```matlab
q_eq = compute_equilibrium_2DOF(C_i, L1, L2, L3)
```

**Inputs:**
| Parameter | Description | Typical value |
|-----------|-------------|---------------|
| `C_i` | Yeoh coefficients `[C1, C2, C3]` | `[3.62, 0.43, -0.57]×10⁵` |
| `L1` | Natural (undeformed) length of DEA | `23.5 × 10⁻³` m |
| `L2` | DEA width | `77.7 × 10⁻³` m |
| `L3` | DEA thickness | `0.05 × 10⁻³` m |

**Method:** Uses MATLAB's `fsolve` starting from `q0 = [0; -0.051]` with tolerances of `1e-12`. The gradient `G` is evaluated by central finite differences on the Yeoh potential energy function `V_DE`.

The **Yeoh invariant** used is:
```
s_i = (l_i² / L1²) + (2·L1 / l_i) - 3
```
and the potential energy for each actuator is:
```
V_DE = Σⱼ 2·L1·L2·L3·Cⱼ·sᵢʲ   (j = 1, 2, 3)
```

---

### `modal_analysis_2DOF.m`

**Purpose:** Main **analysis script** — performs symbolic derivation of the stiffness matrix, computes the equilibrium point, and carries out modal analysis. Also serves as the top-level launcher for simulations and optimisations.

**Workflow:**
1. Loads `params_ws.mat`
2. Builds the symbolic potential energy `V_DE(x1, x2)` using the Yeoh model
3. Computes `G = ∂V_DE/∂q` symbolically
4. Calls `compute_equilibrium_2DOF` to find `q_eq`
5. Evaluates the stiffness matrix `K = ∂G/∂q|_{q_eq}`
6. Solves the eigenvalue problem `K·φ = ω²·M·φ` to obtain modal frequencies and mode shapes

**Mass matrix (2DOF):**
```matlab
M_mat = [M_front,  0;     % M_front = M1 + M3 = 0.03997 + 0.03 = 0.06997 kg
         0,        M2];   % M2 = 0.04486 kg
```

The commented-out sections at the bottom of the script show how to:
- Run a frequency sweep (`run_frequency_sweep_update_2DOF`)
- Launch the Kelvin-Voigt optimiser (`optimize_tensegrity_KV_2DOF_multistage_update`)
- Optimise Yeoh parameters for a target resonance frequency (`optimize_yeoh_params`)

**Key parameter:** The active Yeoh coefficients are:
```matlab
C = [3.6174, 0.4328, -0.5692] × 10⁵;
```

---

### `system_dynamics_KV_2DOF.m`

**Purpose:** Implements the **equations of motion** for the 2DOF tensegrity robot with regularised Coulomb friction (forward/backward asymmetry) and frequency-dependent Kelvin-Voigt damping.

**Signature:**
```matlab
q_pp = system_dynamics_KV_2DOF(q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_vec, omega)
```

**Equation of motion:**
```
M·q̈ = J_att·u − G + D_RegCoulomb + D_KV
```

**Friction model (RegCoulomb):** A smooth approximation of static/kinetic Coulomb friction with independent forward and backward coefficients to reproduce the directional ratchet locomotion:
- Transition function: `trans(v) = 1 − tanh(α·v²)`
- Effective coefficient: `μ_eff = μ_c + (μ_s − μ_c)·trans(v)`
- Directional blend: `μ_blend(v) = μ_eff_forward + g_b(v)·(μ_eff_backward − μ_eff_forward)`
- Force: `F_x = −F_n · μ_blend · tanh(β·v)`

**Kelvin-Voigt damping:**
- Effective damping: `d_KV_eff = d_KV_base + d_KV2·ω`
- Damping force: `D_KV = −d_KV_eff · J_att · J_attᵀ · q̇`

**Parameter vector `mu_params` [6×1]:**
| Index | Symbol | Description |
|-------|--------|-------------|
| 1 | `μ_s_f` | Static friction coefficient — front body |
| 2 | `μ_c_f` | Kinetic friction coefficient — front body |
| 3 | `μ_s_b` | Static friction coefficient — rear body |
| 4 | `μ_c_b` | Kinetic friction coefficient — rear body |
| 5 | `α` | Transition sharpness [s²/m²] |
| 6 | `β` | Tanh directionality scale [s/m], clamped to ≤ 200 |

**Parameter vector `d_KV_vec` [2×1]:**
| Index | Symbol | Description |
|-------|--------|-------------|
| 1 | `d_KV_base` | Constant KV damping [N·s/m] |
| 2 | `d_KV2` | Frequency-dependent KV coefficient [N·s²/m] |

This function is called inside the Simulink model `tensegrity_robot_shift_2DOF.slx` via a MATLAB Function block.

---

### `plot_tensegrity_robot_2DOF.m`

**Purpose:** Produces a **static 2D visualisation** of the tensegrity robot configuration for a given set of body-node coordinates.

**Signature:**
```matlab
plot_tensegrity_robot_2DOF(p, d, c)
```

The plot shows:
- **Front body** (blue): structural connections between nodes `p1…p5`
- **Rear body** (red): structural connections between nodes `d1…d5`
- **DEA springs** (dashed, colour-coded): the four actuator segments `DE1…DE4` with their current lengths annotated in mm
- Node labels, body centre markers, and axis auto-scaling with margins

Typical usage after computing kinematics:
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD_2DOF(0, -0.051);
plot_tensegrity_robot_2DOF(p, d, c);
```

---

### `trajectory_animation_2DOF.m`

**Purpose:** **Post-simulation interactive animation** script. Reads output signals from a completed Simulink simulation (stored in `out`) and plays back the robot motion frame by frame.

**Required workspace variable:** `out` — a Simulink `SimulationOutput` object containing:
| Signal | Content |
|--------|---------|
| `out.coms` | Body centres `c1`, `c2` over time `[2×2×N]` |
| `out.p_body` | Front body nodes `p1…p5` over time `[2×5×N]` |
| `out.d_body` | Rear body nodes `d1…d5` over time `[2×5×N]` |
| `out.q` | Generalised positions `[x1; x2]` `[2×N]` |
| `out.q_dot` | Generalised velocities `[ẋ1; ẋ2]` `[2×N]` |

**Features:**
- Time limit configurable via `t_max_anim` (default: 5 s)
- Playback speed control via `speed_factor`
- Interactive pause / stop / restart via figure buttons (`UserData` struct)
- Fixed axes for stable visualisation during playback

---

### `run_frequency_sweep_update_2DOF.m`

**Purpose:** Runs a **frequency sweep simulation** over a user-defined set of frequencies, computes the mean locomotion velocity at steady state for each frequency, and compares results against experimental data using NRMSE.

**Signature:**
```matlab
run_frequency_sweep_update_2DOF(mu_params, d_KV_vec, C_i, q0, f_vec, Tsim, V_max, t_regime)
```

**Workflow:**
1. Loads experimental data from `..\ground_truth_avg_speed\Plot(mean of everything).fig`
2. Assigns all model parameters to the base workspace
3. Iterates over `f_vec`, sets `omega` and `tau`, runs the Simulink model
4. Extracts steady-state velocity of body 1 (`x1`) by numerical differentiation
5. Computes global RMSE and NRMSE (normalised by experimental range)
6. Plots simulation vs. experiments on a single figure

**Output metrics printed to console:**
- Per-frequency: simulated speed, experimental speed, absolute error, simulation time
- Global: RMSE [mm/s], NRMSE [%], total simulation time

**Default parameters:**
| Parameter | Default |
|-----------|---------|
| `f_vec` | `[15 20 25 30 35 37.5 40 45 50 55 60]` Hz |
| `Tsim` | 10 s |
| `V_max` | 1.1 N |
| `t_regime` | 2 s (steady-state start) |

---

### `optimize_tensegrity_KV_2DOF_multistage_update.m`

**Purpose:** **Multi-stage Bayesian optimiser** that identifies the full parameter set of the KV friction model by minimising the weighted RMSE between simulated and experimental frequency-speed curves.

**Strategy:** Three sequential stages, each narrowing the search around a known-good initial point:

| Stage | Variables optimised | Max evaluations |
|-------|---------------------|-----------------|
| Stage 1 | `μ_s_f`, `μ_c_f`, `μ_s_b`, `μ_c_b` (friction coefficients) | 45 |
| Stage 2 | `α`, `β`, `d_KV_base` (transition sharpness + KV damping) | 50 |
| Stage 3 | `C1_scale` (Yeoh C1 scaling factor, constrained near 1.0) | 40 |

**Key features:**
- Uses MATLAB's `bayesopt` with `expected-improvement-per-second-plus` acquisition function
- Checkpoint system: intermediate results saved to `.mat/chkp_stage{1,2,3}.mat`; optimisation can be resumed after interruption by setting `RESUME_CHECKPOINT = true`
- Optimisation frequencies focused on the peak and flanks of the resonance curve: `[20, 35, 37.5, 40, 45, 50]` Hz, with frequency-dependent weights (`w_freq`) that emphasise the resonance peak at 37.5 Hz
- Physical constraints enforced: `μ_c < μ_s`, `C1_scale ∈ [0.93, 1.09]`
- Simulation guard: maximum simulation timeout of 45 s per evaluation, with batch time limit of 300 s

**Cost function (Stage-aware):**
```
J = √(Σ wᵢ·(vSim_i − vExp_i)²) / Σwᵢ  +  0.45·MAE  +  penalty(C1_scale)
```

**Best-known parameters** (used as initial point and stored in the script):
```matlab
mu_best    = [2.0129, 0.7565, 6.1577, 1.4610]
alpha_best = 5258.2
beta_best  = 21.3658
d_KV_base  = 0.02157
```

---

### `optimize_yeoh_params.m`

**Purpose:** Optimises the three **Yeoh hyperelastic coefficients** `[C1, C2, C3]` so that the second modal frequency of the linearised system matches a target value.

**Signature:**
```matlab
C_opt = optimize_yeoh_params(L1, L2, L3, target_freq)
```

**Method:** Uses `fminsearch` to minimise `(f_modal_2 − f_target)²`, where `f_modal_2` is obtained by:
1. Solving for the equilibrium point via `compute_equilibrium_2DOF`
2. Computing the numerical stiffness matrix `K` by central finite differences on `G(q)`
3. Solving the eigenvalue problem `M⁻¹K·φ = ω²·φ` and returning the second (highest) frequency

**Typical usage:**
```matlab
C_opt = optimize_yeoh_params(23.5e-3, 77.7e-3, 0.05e-3, 47);
% Optimises C to target 47 Hz second modal frequency
```

---

### `tensegrity_robot_shift_2DOF.slx`

**Purpose:** Simulink block diagram implementing the **full closed-loop simulation** of the 2DOF tensegrity robot.

**Architecture:**
- **Input signal generator:** Produces voltage waveforms `vDE1…vDE4` at frequency `omega` with amplitude `V_max` and phase delay `tau`. The actuation pattern drives forward locomotion via the ratchet friction effect
- **MATLAB Function block (`robot_dynamics`):** Calls `system_dynamics_KV_2DOF` with all parameters read from the base workspace
- **Outputs logged:** `q`, `q_dot`, `coms`, `p_body`, `d_body` (body node trajectories for animation)

**Base workspace variables required before simulation:**
| Variable | Description |
|----------|-------------|
| `mu_params` | `[1×6]` friction + transition parameters |
| `d_KV_vec` | `[1×2]` KV damping coefficients |
| `C` | `[1×3]` Yeoh coefficients |
| `q0` | `[2×1]` initial condition |
| `V_max` | Actuation voltage amplitude |
| `omega` | Excitation angular frequency [rad/s] |
| `tau` | Phase delay [s] |

**Solver settings (set by the optimiser):** `ode15s`, `RelTol = 1e-2`, `AbsTol = 1e-3`, `MaxStep = 0.001 s`.

---

### `params_ws.mat`

**Purpose:** Pre-saved MATLAB workspace file containing model parameters and potentially previously computed quantities (e.g. symbolic expressions, identified parameter sets). Loaded at the top of `modal_analysis_2DOF.m` with:
```matlab
load("params_ws.mat");
```

---

## Quick Start

### 1 — Compute equilibrium and modal frequencies
Open and run `modal_analysis_2DOF.m`. The script will:
- Compute the equilibrium position (`q_eq`)
- Display the stiffness matrix `K` and mass matrix `M`
- Print the two modal frequencies (Hz) and the corresponding mode shapes

### 2 — Visualise a configuration
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD_2DOF(0, -0.051);
plot_tensegrity_robot_2DOF(p, d, c);
```

### 3 — Run a frequency sweep
```matlab
C       = [3.6174, 0.4328, -0.5692]*1e5;
q_eq    = compute_equilibrium_2DOF(C, 23.5e-3, 77.7e-3, 0.05e-3);
mu_params = [1.9309, 0.74828, 5.2592, 1.7995, 5300, 22];
d_KV_vec  = [0.02157, 0];
f_vec     = [15 20 25 30 35 37.5 40 45 50 55 60];
run_frequency_sweep_update_2DOF(mu_params, d_KV_vec, C, q_eq, f_vec, 10, 0.1107, 2);
```

### 4 — Run the parameter optimiser
From inside `modal_analysis_2DOF.m`, uncomment and run:
```matlab
optimize_tensegrity_KV_2DOF_multistage_update()
```
Ensure `V_max`, `C`, and `q0` are already in the base workspace. Checkpoints are saved automatically to the `.mat/` subfolder.

### 5 — Animate a simulation result
After running a Simulink simulation that produces `out`:
```matlab
trajectory_animation_2DOF   % (run as a script, not a function)
```

---

## Dependencies

| Requirement | Version |
|-------------|---------|
| MATLAB | R2021b or later recommended |
| Simulink | Required for `.slx` model and `sim()` calls |
| Optimization Toolbox | Required for `fsolve`, `fminsearch`, `bayesopt` |
| Symbolic Math Toolbox | Required for symbolic derivation in `modal_analysis_2DOF.m` |

All `.m` files in this folder are mutually dependent. The call hierarchy is:

```
modal_analysis_2DOF
 ├── tensegrity_robot_kinematics_CAD_2DOF
 ├── spring_displacement_2DOF
 ├── compute_equilibrium_2DOF
 │    ├── tensegrity_robot_kinematics_CAD_2DOF
 │    └── spring_displacement_2DOF
 └── run_frequency_sweep_update_2DOF
      └── tensegrity_robot_shift_2DOF.slx
           └── system_dynamics_KV_2DOF
```

---

## Notes

- The experimental reference data (`.fig` file with mean locomotion speed) must be located at the relative path `../ground_truth_avg_speed/Plot(mean of everything).fig` for the frequency sweep and optimiser to work.
- The Simulink model uses **FastRestart** during optimisation to avoid repeated model initialisation overhead; it is turned off after the sweep.
- `d_KV2` is currently fixed to `0` in the optimiser (frequency-dependent KV term disabled), meaning `d_KV_eff = d_KV_base`.
- The `m=4` actuator case applies a factor of `2` in the potential energy sum (not `3×2`, which is reserved for `m=2` or `m=3` configurations).

---

---

# Tensegrity Robot — 6DOF Locomotion Model

## Overview

This folder contains the **full 6-DOF MATLAB/Simulink codebase** for the tensegrity robot. Compared to the 2DOF model, this formulation retains all six generalised coordinates for each rigid body:

```
q = [x1; y1; alpha1; x2; y2; alpha2]
```

where `x`, `y` are the planar translations and `alpha` is the in-plane rotation (yaw) of each body. This allows the model to capture lateral drift, body rotation, and coupled locomotion modes that the 2DOF simplification cannot represent.

The 6DOF model introduces a richer friction model that distinguishes between longitudinal (X), lateral (Y), and rotational (yaw) friction, each with independent forward/backward or clockwise/counter-clockwise coefficients. It also introduces a full modal analysis pipeline with automatic computation of actuation gain and phase patterns for selective modal excitation.

---

## Folder Structure

```
📁 (this folder)
├── tensegrity_robot_kinematics_CAD.m            # Full 6DOF kinematics (translations + rotations)
├── spring_displacement.m                        # DEA spring length computation (6DOF version)
├── compute_equilibrium_6DOF.m                   # Equilibrium solver for the 6DOF system
├── main_6DOF.m                                  # Main script: symbolic derivation, modal analysis, launcher
├── modal_analysis_tensegrity_6DOF.m             # Modal analysis + actuation gain/phase computation
├── system_dynamics_KV_6DOF.m                    # Equations of motion (11-param RegCoulomb + KV)
├── system_dynamics_modal_6DOF.m                 # Equations of motion (15-param extended friction)
├── plot_tensegrity_robot.m                      # Static robot configuration visualiser
├── trajectory_simulation_fixed_axes.m           # Post-simulation interactive animation
├── run_frequency_sweep_update_6DOF.m            # Frequency sweep simulation vs. experiments
├── optimize_tensegrity_KV_6DOF_multistage.m     # 6-stage Bayesian parameter optimiser
├── test_modal_actuation_update.m                # Automated modal/non-modal actuation test harness
├── extract_and_plot_with_nrmse.m                # Utility to reload a .fig and replot with NRMSE
├── tensegrity_robot_6DOF.slx                    # Simulink model — KV dynamics (11-param friction)
├── tensegrity_modal_6DOF.slx                    # Simulink model — extended modal friction (15-param)
└── params_ws.mat                                # Pre-saved workspace parameters
```

---

## File Descriptions

### `tensegrity_robot_kinematics_CAD.m`

**Purpose:** Full 6DOF forward kinematics — computes the absolute 2D positions of all structural nodes for both bodies given the six generalised coordinates, including in-plane rotation.

**Signature:**
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD(x1, y1, alpha1, x2, y2, alpha2)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `x1`, `y1` | Translation of the front body centre [m] |
| `alpha1` | In-plane rotation of the front body [rad] |
| `x2`, `y2` | Translation of the rear body centre [m] |
| `alpha2` | In-plane rotation of the rear body [rad] |

**Outputs:**
| Variable | Size | Description |
|----------|------|-------------|
| `p` | `[2×5]` | Absolute positions of front-body nodes `p1…p5` |
| `d` | `[2×5]` | Absolute positions of rear-body nodes `d1…d5` |
| `c` | `[2×2]` | Body centres `[c1, c2]` |

The key difference from the 2DOF version is the presence of explicit rotation matrices `R1` and `R2` (2×2 planar rotation matrices built from `alpha1`, `alpha2`) that rotate each node offset from the body frame to the world frame. This function accepts both numeric and symbolic inputs, making it compatible with both the symbolic energy derivation in `main_6DOF.m` and the numerical simulation pipeline.

---

### `spring_displacement.m`

**Purpose:** Computes the current lengths of the four DEA springs connecting the front and rear bodies. This is the 6DOF counterpart of `spring_displacement_2DOF.m` and is functionally identical in interface, since the spring geometry (node pairing) does not change between the 2DOF and 6DOF cases.

**Signature:**
```matlab
x = spring_displacement(p_front, d_rear)
```

**Output:** `x` — `[4×1]` vector of spring Euclidean lengths:
- `x(1)` → `P2–D2`
- `x(2)` → `P5–D5`
- `x(3)` → `P4–D4`
- `x(4)` → `P3–D3`

Works identically with numeric and symbolic inputs.

---

### `compute_equilibrium_6DOF.m`

**Purpose:** Finds the static equilibrium `q_eq = [x1; y1; α1; x2; y2; α2]` by solving `G(q) = dV/dq = 0` for the 6DOF system using `fsolve`.

**Signature:**
```matlab
[q_eq, exitflag, output] = compute_equilibrium_6DOF(C_i, L1, L2, L3, q0)
```

**Inputs:**
| Parameter | Description | Typical value |
|-----------|-------------|---------------|
| `C_i` | Yeoh coefficients `[C1, C2, C3]` | `[3.6174, 0.4328, -0.5692]×10⁵` |
| `L1` | DEA natural length | `23.5 × 10⁻³` m |
| `L2` | DEA width | `77.7 × 10⁻³` m |
| `L3` | DEA thickness | `0.05 × 10⁻³` m |
| `q0` | Initial guess `[6×1]` | `[-0.001615, 0, 0, -0.049419, 0, 0]` |

The gradient `G` is evaluated by central finite differences (`ε = 1e-7`) applied to the Yeoh potential energy `V_DE`. The Yeoh coefficients are replicated into a `[4×3]` matrix (one row per DEA). The solver is configured with tolerances of `1e-12` and up to 5000 function evaluations. Compared to the 2DOF version, this function also returns `exitflag` and `output` for external diagnostic use.

---

### `main_6DOF.m`

**Purpose:** Main **analysis and launcher script** for the 6DOF model. Performs the full symbolic derivation of the potential energy gradient and actuation Jacobian, computes the equilibrium point, runs modal analysis, and provides the starting point for simulations, optimisations, and modal actuation tests.

**Workflow:**
1. Loads `params_ws.mat`
2. Declares all symbolic variables (`x1, y1, alpha1, x2, y2, alpha2`, voltage symbols, friction symbols)
3. Builds the symbolic potential energy `V_DE(q)` using the Yeoh model with `C` replicated as a `[6×3]` matrix
4. Computes `G = ∂V_DE/∂q` and the actuation Jacobian `J_att = [∂l_DEᵢ/∂q]` symbolically
5. Defines the full inertia matrices `Z1`, `Z2`, and the generalised mass matrix `M`
6. Calls `compute_equilibrium_6DOF` to find `q_eq`
7. Calls `modal_analysis_tensegrity_6DOF` to compute modal frequencies, eigenvectors, and DE gain/phase patterns
8. Runs `test_modal_actuation_update` to simulate the robot response when driven at a selected modal frequency

**Mass and inertia:**
```
Z1 = diag([M_front, M_front, I_front_tot])   % M_front = 0.06997 kg
Z2 = diag([M2, M2, I_back])                  % M2 = 0.04486 kg
I_front_tot = I_front + I_cylinder = 89.414×10⁻⁶ + (cylinder contribution) kg·m²
I_back = 85.228×10⁻⁶ kg·m²
```

The commented-out sections at the bottom of the script demonstrate how to:
- Run a full frequency sweep (`run_frequency_sweep_update_6DOF`)
- Launch the multi-stage Bayesian optimiser (`optimize_tensegrity_KV_6DOF_multistage`)
- Export equations of motion to a Simulink MATLAB Function block via `matlabFunctionBlock`

---

### `modal_analysis_tensegrity_6DOF.m`

**Purpose:** Performs a complete **modal analysis** of the linearised 6DOF system at the equilibrium point and computes, for each mode, the optimal actuation gain and phase pattern for the four DEA springs.

**Signature:**
```matlab
[omega_n, freq_Hz, Phi, gains, phases] = modal_analysis_tensegrity_6DOF(q_sym, G_sym, M_sym, J_att, q_eq)
```

**Outputs:**
| Variable | Size | Description |
|----------|------|-------------|
| `omega_n` | `[6×1]` | Natural frequencies [rad/s], sorted ascending |
| `freq_Hz` | `[6×1]` | Natural frequencies [Hz] |
| `Phi` | `[6×6]` | Mass-normalised modal matrix (columns = mode shapes) |
| `gains` | `[4×6]` | Normalised DE gain for each mode (0 to 1) |
| `phases` | `[4×6]` | DE phase for each mode [rad] (0 = in-phase, π = anti-phase) |

**Algorithm (6 steps):**

1. **Numerical evaluation at equilibrium:** Substitutes `q_sym = q_eq` into the symbolic `G`, `M`, and `J_att` to obtain numerical matrices. `J_att` is forced to `double` at this step to prevent downstream symbolic errors.

2. **Generalised eigenvalue problem:** Solves `K·φ = ω²·M·φ` using `eig(K, M_num)` (more numerically stable than `eig(M\K)`). Negative eigenvalues (rigid-body modes with numerical noise) are clamped to zero.

3. **Mass normalisation:** Each eigenvector is scaled so that `φᵣᵀ·M·φᵣ = 1`.

4. **Modal actuation projection:** For each mode `r`:
   - Computes the modal projection: `J_modal_r = J_attᵀ · φᵣ` (how much each DE deforms in mode `r`)
   - Computes the minimum-norm actuation vector: `u_vec = J_modal_r / (J_modal_rᵀ · J_modal_r)`
   - Normalises gains to `[0, 1]`; sets phase to `π` for negative components

5. **Output assignment**

6. **Console report:** Prints three formatted tables — mode summary (frequency + actuability), mass-normalised eigenvectors, DE gains, and DE phases in degrees.

**Resulting actuation signal for mode `r`, actuator `i`:**
```
u_i(t) = F_amp × gains(i,r) × sin(ω_n(r)·t + phases(i,r))
```

---

### `system_dynamics_KV_6DOF.m`

**Purpose:** Implements the **equations of motion** for the 6DOF tensegrity robot. This is the standard dynamics function used with `tensegrity_robot_6DOF.slx`, featuring an 11-parameter friction model.

**Signature:**
```matlab
q_pp = system_dynamics_KV_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_base)
```

**Equation of motion:**
```
M·q̈ = J_att·u − G + D_friction + D_KV
```

**Friction model overview:** All friction forces are computed in each body's local frame and then transformed back to the world frame via the rotation matrices `R_wb` (world→body) and `R_bw` (body→world).

**Parameter vector `mu_params` [11×1]:**
| Index | Symbol | Description |
|-------|--------|-------------|
| 1 | `μ_s_x_fwd` | Static friction, longitudinal forward |
| 2 | `μ_c_x_fwd` | Kinetic friction, longitudinal forward |
| 3 | `μ_s_x_bwd` | Static friction, longitudinal backward |
| 4 | `μ_c_x_bwd` | Kinetic friction, longitudinal backward |
| 5 | `μ_s_y` | Static friction, lateral (shared) |
| 6 | `μ_c_y` | Kinetic friction, lateral (shared) |
| 7 | `μ_s_rot` | Static friction, rotational yaw (shared) |
| 8 | `μ_c_rot` | Kinetic friction, rotational yaw (shared) |
| 9 | `α_fric` | Stribeck transition scale [s²/m²] |
| 10 | `β_fric` | Directional tanh steepness [s/m], clamped ≤ 200 |
| 11 | `d_visc` | Linear viscous coefficient [s⁻¹] |

The longitudinal friction on X uses the same asymmetric forward/backward tanh-blend as the 2DOF model. Lateral (Y) and rotational friction use the symmetric regularised Coulomb formula. A linear viscous term `−d_visc · Fₙ · v` is added to both X and Y channels. The Kelvin-Voigt damping `d_KV_base` (scalar) acts on the DEA elongation rates: `D_KV = −d_KV_base · J_att · J_attᵀ · q̇`.

---

### `system_dynamics_modal_6DOF.m`

**Purpose:** Extended dynamics function for the **modal actuation Simulink model** (`tensegrity_modal_6DOF.slx`). Uses a 15-parameter friction model that gives independent directional coefficients to all three friction channels.

**Signature:**
```matlab
q_pp = system_dynamics_modal_6DOF(q, q_p, u, Z1, Z2, J_att, G, M, mu_params, d_KV_base)
```

This function shares the same equation of motion structure as `system_dynamics_KV_6DOF` but extends the friction parameterisation:

**Parameter vector `mu_params` [15×1]:**
| Indices | Channel | Direction split |
|---------|---------|-----------------|
| 1–4 | Longitudinal X | forward (`+vx`) vs. backward (`−vx`) — same as KV version |
| 5–8 | Lateral Y | right (`+vy`) vs. left (`−vy`) — **new** |
| 9–12 | Rotational yaw | clockwise (`+ω`) vs. counter-clockwise (`−ω`) — **new** |
| 13 | `α_fric` | Stribeck transition scale |
| 14 | `β_fric` | Directional tanh steepness |
| 15 | `d_visc` | Linear viscous coefficient |

The directional-blend logic for Y and rotation is identical to the X logic: a `tanh`-based smooth transition between two independent static/kinetic coefficient pairs. This allows the model to represent asymmetric lateral and rotational friction, which is physically motivated by the robot's asymmetric foot geometry.

---

### `plot_tensegrity_robot.m`

**Purpose:** Produces a basic **static 2D visualisation** of the 6DOF robot configuration. This is a simpler version of `plot_tensegrity_robot_2DOF.m` — it displays the same node structure and spring connections but without distance annotations or auto-scaled axes.

**Signature:**
```matlab
plot_tensegrity_robot(p, d, c)
```

Typical usage:
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD(0, 0, 0, -0.049, 0, 0);
plot_tensegrity_robot(p, d, c);
```

---

### `trajectory_simulation_fixed_axes.m`

**Purpose:** **Post-simulation interactive animation** script for the 6DOF model. Reads body-node trajectories from a completed Simulink simulation (`out`) and plays back the robot motion in a fixed-axes figure window.

**Required workspace variable:** `out` — a Simulink `SimulationOutput` object with the same signal structure as the 2DOF animation (`coms`, `p_body`, `d_body`, `q`).

**Additional features vs. the 2DOF version:**
- Supports a **time window** defined by `t_min_anim` and `t_max_anim` (both can be `inf`)
- Uses **global variables** (`anim_paused`, `anim_stop`, `anim_restart`, `anim_speed_factor`) for interactive playback control, rather than a `UserData` struct

---

### `run_frequency_sweep_update_6DOF.m`

**Purpose:** Runs a **frequency sweep simulation** over a user-defined frequency vector using the 6DOF Simulink model and compares steady-state locomotion velocity against experimental data.

**Signature:**
```matlab
run_frequency_sweep_update_6DOF(mu_params, d_KV_vec, C_i, q0, f_vec, Tsim, V_max, t_regime)
```

**Key differences from the 2DOF sweep:**
- Expects `mu_params` as an **11-element** vector (validated by `assert`)
- The C matrix `C_i` is automatically expanded from `[1×3]` to `[6×3]` before being assigned to the workspace
- Only `d_KV_vec(1)` (the constant term `d_KV_base`) is used; the frequency-dependent term is not passed to the 6DOF model
- **Velocity is computed as the average of both bodies:** `v = 0.5·(ẋ₁ + ẋ₂)` at steady state — this matches the cost function used in the optimiser, ensuring consistent metric computation
- Experimental data is interpolated to the simulation frequency vector using `interp1` (rather than nearest-neighbour lookup as in the 2DOF version)

The output figure and console table format are identical to the 2DOF version.

---

### `optimize_tensegrity_KV_6DOF_multistage.m`

**Purpose:** **Six-stage Bayesian optimiser** (v13) for identifying all parameters of the 6DOF KV friction model by minimising a weighted RMSE against the experimental frequency–speed curve.

**Strategy:** Six sequential stages, each targeting a different subset of parameters, with seeds initialised from the best result of the previous stage:

| Stage | Variables optimised | Parameters | Max evals |
|-------|---------------------|------------|-----------|
| Stage 1 | Longitudinal X + rotational friction | `μ_s_x_fwd`, `μ_c_x_fwd`, `μ_s_x_bwd`, `μ_c_x_bwd`, `μ_s_rot`, `μ_c_rot` | 50 |
| Stage 2 | Lateral Y friction | `μ_s_y`, `μ_c_y` | 25 |
| Stage 3 | Linear viscous damping | `d_visc_base` | 30 |
| Stage 4 | Stribeck + KV damping (widened range) | `α`, `β`, `d_KV_base` | 80 |
| Stage 5 | Joint refinement of damping+friction peak | `d_visc`, `α`, `β`, `d_KV_base`, `μ_s_y` | 80 |
| Stage 6 | Micro-refinement ±5% of Stage 5 best | all 11 parameters | 60 |

**Cost function:**
```
J = √(Σ wᵢ·(vSim_i − vExp_i)²) / Σwᵢ   (weighted RMSE)
```

**Optimisation frequencies and weights (v13):**
```
f_opt  = [15  20   25   30   35   37.5  40   45   50   55]  Hz
w_opt  = [3.5 3.5  4.0  4.0  8.0  4.5  4.0  6.5  5.0  2.0]
```
The high weight at 35 Hz targets the largest identified error (−24 mm/s); the weight at 45 Hz addresses the second largest (−22 mm/s) compared to earlier versions.

**Key features:**
- Checkpoint system saves each stage result to `.mat/chkp_v13_s{1..6}.mat`; can resume from any stage via `START_FROM_STAGE`
- Automatically copies Stage 1–3 checkpoints from a previous v12 run if present
- Simulation guard: 45 s per-simulation timeout, 350 s batch time limit, up to 8 consecutive failures tolerated
- `ensure_model_loaded` helper guarantees the Simulink model is open before the optimisation loop
- Final sweep runs over all 11 frequencies after optimisation and produces a saved `.fig` and `.png`

**Best-known seed parameters (v12, used as Stage 1 starting point):**
```matlab
mu_s_x_fwd = 1.6248,  mu_c_x_fwd = 0.053162
mu_s_x_bwd = 3.0929,  mu_c_x_bwd = 0.06911
mu_s_rot   = 0.35,    mu_c_rot   = 0.04144
mu_s_y     = 2.7847,  mu_c_y     = 0.25024
alpha      = 8112.9,  beta       = 23.677
d_KV_base  = 0.056478, d_visc_base = 0.005
```

---

### `test_modal_actuation_update.m`

**Purpose:** Automated **test harness** for evaluating robot locomotion performance when driven at a modal frequency with gains and phases derived from `modal_analysis_tensegrity_6DOF`. Supports both modal tests (derived from eigenvectors) and non-modal heuristic tests (from a built-in pattern library).

**Signature:**
```matlab
results = test_modal_actuation_update(gain_matrix, phase_matrix, omega_n, ...)
```

**Operating modes:**
- **Modal test** (`k ≤ N_modes`): gains and phases are taken from `gain_matrix(:,k)` and `phase_matrix(:,k)`. The function reads the modal eigenvector to identify which DOF axes (X, Y, rotation) are active in the mode and automatically generates a Cartesian product of friction variants (up to 3×3×3 = 27 simulation runs per mode).
- **Non-modal test** (`k > N_modes`): uses a built-in library of physically motivated actuation patterns targeting specific axis combinations (`X+Rot`, `X+Y`, `Y+Rot`). The library can be overridden via the `'NonModalTests'` name-value argument.

**Key optional parameters:**
| Name | Default | Description |
|------|---------|-------------|
| `'ModelName'` | `'tensegrity_modal_6DOF'` | Simulink model to use |
| `'kList'` | `[4 5 6]` | Mode/test indices to run |
| `'PhiMatrix'` | — | Mass-normalised eigenvector matrix `[6×M]` |
| `'MuMin'` | `0.05` | Low friction value for variants |
| `'MuMax'` | `10.0` | High friction value for variants |

**Output `results` struct array** (one element per `k`):
- `.k` — mode/test index
- `.test_label` — `'modal'` or the library entry name
- `.runs` — struct array with per-variant fields: `.label`, `.q_delta` [mm or rad], `.v_mean`, `.v_max`, `.v_min`

Friction variant labels are automatically generated (e.g. `'X:sym / Y:low_pos / R:high'`) to facilitate systematic comparison across runs.

---

### `extract_and_plot_with_nrmse.m`

**Purpose:** **Post-processing utility** that reloads an existing `.fig` file containing a previous simulation-vs-experiment comparison plot, extracts the data programmatically, computes RMSE and NRMSE, and produces a new clean figure with the metrics embedded in the title.

**Signature:**
```matlab
extract_and_plot_with_nrmse(figPath)
```

**Workflow:**
1. Opens the `.fig` file invisibly
2. Identifies simulation (blue circle scatter) and experimental (red square scatter) data by colour
3. Extracts the dashed trend line if present
4. Interpolates simulation data to experimental frequencies for fair RMSE computation
5. Computes `NRMSE = (RMSE / range(v_exp)) × 100%`
6. Creates a new figure with title: `"Experiments vs Simulation - 6DOF | RMSE = XX.XX mm/s | NRMSE = XX.XX %"`
7. Saves the new figure to `.fig/exp_vs_results_6dof_with_nrmse.fig` and `.png`

Typical usage:
```matlab
extract_and_plot_with_nrmse('.fig\exp_vs_results_6dof_v12.fig')
```

---

### `tensegrity_robot_6DOF.slx`

**Purpose:** Simulink block diagram for the **standard 6DOF KV simulation**, using `system_dynamics_KV_6DOF` (11-parameter friction model).

**Base workspace variables required:**
| Variable | Size | Description |
|----------|------|-------------|
| `mu_params` | `[11×1]` | Friction + transition parameters |
| `d_KV_base` | scalar | Kelvin-Voigt damping coefficient |
| `C` | `[6×3]` | Yeoh coefficients (replicated per DE) |
| `q0` | `[6×1]` | Initial condition |
| `V_max` | scalar | Actuation voltage amplitude |
| `omega` | scalar | Excitation angular frequency [rad/s] |
| `tau` | scalar | Input low-pass filter time constant [s] |

---

### `tensegrity_modal_6DOF.slx`

**Purpose:** Simulink block diagram for the **modal actuation simulation**, using `system_dynamics_modal_6DOF` (15-parameter extended friction model). Used by `test_modal_actuation_update` to evaluate modal locomotion patterns.

**Additional base workspace variables required (beyond those of `tensegrity_robot_6DOF.slx`):**
| Variable | Size | Description |
|----------|------|-------------|
| `mu_params` | `[15×1]` | Extended friction vector (15 parameters) |
| `gains` | `[4×1]` | Per-mode DE actuation gains |
| `phases` | `[4×1]` | Per-mode DE actuation phases |

---

## Quick Start

### 1 — Compute equilibrium and modal analysis
Open and run `main_6DOF.m`. The script will print the equilibrium position, stiffness matrix, mass matrix, and all six modal frequencies along with DE gain/phase tables.

### 2 — Visualise a configuration
```matlab
[p, d, c] = tensegrity_robot_kinematics_CAD(0, 0, 0, -0.049419, 0, 0);
plot_tensegrity_robot(p, d, c);
```

### 3 — Run a frequency sweep
```matlab
C       = repmat([3.6174, 0.4328, -0.5692]*1e5, 6, 1);   % [6×3]
q0      = q_eq';   % from main_6DOF
mu_params = [1.6248, 0.053162, 3.0929, 0.06911, 2.7847, 0.25024, ...
             0.35, 0.04144, 8112.9, 23.677, 0.005];
d_KV_vec  = [0.056478, 0];
f_vec     = [15 20 25 30 35 37.5 40 45 50 55 60];
run_frequency_sweep_update_6DOF(mu_params, d_KV_vec, C, q0, f_vec, 10, 0.1107, 2);
```

### 4 — Run the parameter optimiser
Ensure `C`, `q0`, and `V_max` are in the base workspace (run `main_6DOF.m` first), then call:
```matlab
optimize_tensegrity_KV_6DOF_multistage()
```
Set `START_FROM_STAGE = 1` for a fresh run; increase to resume from a later stage.

### 5 — Test modal actuation for a specific mode
```matlab
% After running main_6DOF.m, which produces omega_n, gains, phases:
k = 5;   % 2nd elastic mode
results = test_modal_actuation_update(gains, phases, omega_n, 'kList', k);
```

### 6 — Reannotate an existing results figure with NRMSE
```matlab
extract_and_plot_with_nrmse('.fig\exp_vs_results_6dof_v12.fig')
```

---

## Dependencies

| Requirement | Version |
|-------------|---------|
| MATLAB | R2021b or later recommended |
| Simulink | Required for `.slx` models and `sim()` calls |
| Optimization Toolbox | Required for `fsolve`, `bayesopt` |
| Symbolic Math Toolbox | Required for symbolic derivation in `main_6DOF.m` |
| Statistics and ML Toolbox | Required for `bayesopt` |

The call hierarchy from the main script:

```
main_6DOF
 ├── tensegrity_robot_kinematics_CAD
 ├── spring_displacement
 ├── compute_equilibrium_6DOF
 │    ├── tensegrity_robot_kinematics_CAD
 │    └── spring_displacement
 ├── modal_analysis_tensegrity_6DOF
 └── test_modal_actuation_update
      └── tensegrity_modal_6DOF.slx
           └── system_dynamics_modal_6DOF
```

---

## Notes

- The `C` matrix must be `[6×3]` (not `[1×3]`) when passed to the Simulink model — the sweep and optimiser scripts handle this expansion automatically.
- The 6DOF equilibrium initial guess `q0 = [-0.001615, 0, 0, -0.049419, 0, 0]` has been validated; starting from `[0, 0, 0, 0, 0, 0]` may cause `fsolve` to converge to a wrong solution.
- `system_dynamics_modal_6DOF` (15 params) and `system_dynamics_KV_6DOF` (11 params) are **not interchangeable** — ensure the correct Simulink model is used with each.
- The optimiser versions (v12 → v13) differ primarily in the Stage 4 search range and the addition of Stages 5 and 6; checkpoint files from v12 are automatically reused for Stages 1–3.

---

---

# Tensegrity Robot — Hybrid 2DOF Model (HybridSystem Framework)

## Overview

This folder contains an **alternative 2DOF formulation** of the tensegrity robot based on the **HybridSystem framework** (a MATLAB toolbox for hybrid dynamical systems). Unlike the Simulink-based models in the previous two folders, this implementation treats stick/slip contact transitions as **discrete events** within a formal hybrid system, replacing the smooth regularised Coulomb approximation with an exact two-mode switched model.

The system state is augmented with two discrete contact mode flags (`s1`, `s2` ∈ {0, 1}) — one per body — that switch between:
- **Slip mode** (`s = 1`): the body moves freely; kinetic RegCoulomb friction acts
- **Stick mode** (`s = 0`): the body is locked; static friction exactly balances the net force up to the static limit

Transitions between modes are governed by the hybrid jump/flow logic (`jumpSetIndicator`, `jumpMap`, `flowSetIndicator`, `flowMap`) and are integrated by the HybridSolver. This approach captures the discrete impulsive nature of stick-to-slip and slip-to-stick transitions more faithfully than a smooth tanh approximation, at the cost of requiring the HybridSystem MATLAB toolbox.

The potential energy gradient `G` and the actuation Jacobian `J` are **pre-computed symbolically** and saved as MATLAB function handles in `.mat` files, decoupling the expensive symbolic computation from the simulation loop.

---

## Folder Structure

```
📁 (this folder)
├── tensegrityRobot_twoMode.m      # HybridSystem class — core robot dynamics
├── input_sig.m                    # Square-wave voltage input signal generator
├── single_run.m                   # Single simulation run with best-known parameters
├── opt_code.m                     # Background parallel optimisation via patternsearch
├── symbolic_fcn_final.mat         # Pre-saved: J_f (actuation Jacobian), M_mat (mass matrix)
├── symbolic_fcn.mat               # Intermediate symbolic computation workspace
├── G_matrix.mat                   # Pre-saved: G_f (potential energy gradient function handle)
└── exp_res.mat                    # Experimental ground-truth data (f_gt, v_gt)
```

---

## File Descriptions

### `tensegrityRobot_twoMode.m`

**Purpose:** Core MATLAB class defining the **hybrid dynamical system** for the 2DOF tensegrity robot. Inherits from `HybridSystem` and implements all four hybrid system maps required by the framework.

**Class:** `tensegrityRobot_twoMode < HybridSystem`

**State vector `q` [6×1]:**
| Index | Symbol | Description |
|-------|--------|-------------|
| 1 | `x1` | Position of front body [m] |
| 2 | `x2` | Position of rear body [m] |
| 3 | `ẋ1` | Velocity of front body [m/s] |
| 4 | `ẋ2` | Velocity of rear body [m/s] |
| 5 | `s1` | Discrete mode of front body (0=stick, 1=slip) |
| 6 | `s2` | Discrete mode of rear body (0=stick, 1=slip) |

**Properties:**
| Property | Description |
|----------|-------------|
| `M` | `[2×2]` diagonal mass matrix |
| `J` | Actuation Jacobian function handle `J(x1, x2)` → `[2×4]` |
| `G` | Potential energy gradient handle `G(x1, x2)` → `[2×1]` |
| `u_t` | Input force function handle `u_t(t)` → `[4×1]` |
| `Fc` | Friction parameters `[mu_s_fwd; mu_c_fwd; alpha]` |
| `D` | Kelvin-Voigt damping coefficient `d_KV` (scalar) |
| `Fn` | Pre-computed normal forces `[Fn_front; Fn_rear]` (set by `init()`) |

**Core method — `computeDynamics(x1, x2, v, s, t)`:**

This shared method is called by all four hybrid maps to avoid code duplication. It computes the generalised accelerations given the current state and discrete mode:

```
F_ext = J(x1,x2)·u(t) − G(x1,x2) + D_KV

For each body i:
  if s(i) == 1  (SLIP):
    trans    = 1 − tanh(α·vxᵢ²)
    μ_eff    = μ_c + (μ_s − μ_c)·trans
    β_s      = min(3√α, 200)
    F_coul_i = −Fn_i · μ_eff · tanh(β_s · vxᵢ)
  if s(i) == 0  (STICK):
    F_coul_i = clamp(−F_ext_i,  −Fn_i·μ_s,  +Fn_i·μ_s)

acc = M⁻¹ · (F_ext + F_coulomb)
```

The Kelvin-Voigt term is always active regardless of contact mode:
```
l̇_DE = J(x1,x2)ᵀ · v
D_KV = −d_KV · J(x1,x2) · l̇_DE
```

**Hybrid maps:**

`flowMap(q, t, j)` — Continuous dynamics. Position evolves only for bodies in slip mode (`pos_dot = diag(s) · v`); velocity evolves only for slipping bodies (`vel_dot = diag(s) · acc`). Discrete states have zero derivative.

`jumpMap(q, t)` — Discrete state update. Evaluates jump conditions for each body:
- **Slip → Stick:** `vx ≤ −v_th AND acc ≤ 0 AND s = 1` (body moving backward and dynamics cannot reverse it)
- **Stick → Slip:** `acc ≥ 0 AND s = 0` (net force exceeds static friction limit)

When a jump occurs for body `i`: `s_i` flips (`1 − s_i`) and velocity is reset to 0.

`jumpSetIndicator(q, t)` — Returns `true` if either body satisfies its jump condition (triggers a discrete event).

`flowSetIndicator(q, t)` — Returns `not(jumpSetIndicator)`.

**Initialization helper — `init()`:**
Must be called after setting `M` to pre-compute `Fn = M_diag · g`. Returns the updated object.

**Usage pattern:**
```matlab
my_robot     = tensegrityRobot_twoMode();
my_robot.M   = M_mat;       % [2×2] from symbolic_fcn_final.mat
my_robot.J   = J_f;         % function handle from symbolic_fcn_final.mat
my_robot.G   = G_f;         % function handle from G_matrix.mat
my_robot.u_t = u_t;         % from input_sig
my_robot.Fc  = [mu_s; mu_c; alpha];
my_robot.D   = d_KV;
my_robot     = my_robot.init();

q0      = [0; -0.0478; 0; 0; 1; 0];   % both bodies start in slip mode
tspan_h = [0, 1.0];
jspan   = [0, inf];
config  = HybridSolverConfig('AbsTol', 1e-5, 'RelTol', 1e-5);
sol     = my_robot.solve(q0, tspan_h, jspan, config);
```

---

### `input_sig.m`

**Purpose:** Generates the **square-wave voltage drive signals** for the four DEAs at a given frequency, amplitude, and duration.

**Signature:**
```matlab
[t, u] = input_sig(f, amp, tend)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `f` | Actuation frequency [Hz] |
| `amp` | Voltage amplitude (converted to force via `β_DE`) |
| `tend` | Simulation duration [s] |

**Output:** `u` — `[N×4]` matrix where each column is the drive signal for one DEA. The actuation pattern applies a half-period phase shift between the two body-pairs:
- `u(:,1)` and `u(:,4)` are in phase (front-rear pair A)
- `u(:,2)` and `u(:,3)` are in phase and shifted by half a period (front-rear pair B)

This 90°-shifted two-pair pattern is the standard square-wave drive that produces the asymmetric stick/slip locomotion.

**Sampling:** Fixed at `ts = 1 µs` (1 MHz). This high sampling rate ensures accurate interpolation of the fast transitions in the hybrid solver.

The signal is stored as a `griddedInterpolant` with `'previous'` interpolation method (zero-order hold), which correctly reproduces the square-wave shape when queried at arbitrary solver time steps.

---

### `symbolic_fcn_final.mat`

**Purpose:** Pre-computed symbolic quantities saved as MATLAB function handles, used by both `single_run.m` and `opt_code.m` to avoid rerunning the symbolic derivation at each execution.

**Contents:**
| Variable | Type | Description |
|----------|------|-------------|
| `J_f` | Function handle `J_f(x1, x2)` | Actuation Jacobian `[2×4]` — maps generalised velocities to DEA elongation rates |
| `M_mat` | `[2×2]` double | Diagonal mass matrix `diag([M_front, M_rear])` |

`J_f` is a compiled MATLAB anonymous function generated by `matlabFunction` from the symbolic Jacobian `∂l_DE/∂q`. Being a function handle rather than a symbolic expression, it evaluates at numerical speed inside the ODE integration loop.

---

### `symbolic_fcn.mat`

**Purpose:** Intermediate workspace file from the symbolic computation pipeline. Contains an earlier version of the compiled symbolic functions (`M_mat` and a raw function handle) before finalisation. Used as a scratchpad during the symbolic derivation workflow; the final version of all required handles is in `symbolic_fcn_final.mat`.

---

### `G_matrix.mat`

**Purpose:** Pre-computed potential energy gradient `G` saved as a parametric function handle.

**Contents:**
| Variable | Type | Description |
|----------|------|-------------|
| `G_f` | Function handle `G_f(x1, x2, C)` | Potential energy gradient `[2×1]` — takes positions and Yeoh coefficients as input |

`G_f` accepts the Yeoh coefficient matrix `C` as a third argument, which allows the optimiser to scale `C1` without regenerating the function. Inside the simulation, it is specialised to a fixed `C` via:
```matlab
C  = [k_C1 * 3.6174, 0.4328, -0.5692]*1e5;
Gg = G_f(x1, x2, C);
G_f_fixed = matlabFunction(Gg, 'Vars', [x1, x2]);
```
The resulting `G_f_fixed(x1, x2)` is then passed to the robot object.

The function handle encodes the full Yeoh potential energy gradient for the two-spring model derived from the 2DOF kinematics, with the DEA natural length, width, and thickness embedded as numerical constants.

---

### `exp_res.mat`

**Purpose:** Experimental ground-truth locomotion data used as the optimisation target and for validation plots.

**Contents:**
| Variable | Size | Values |
|----------|------|--------|
| `f_gt` | `[11×1]` | Frequencies: `[15, 20, 25, 30, 35, 37.5, 40, 45, 50, 55, 60]` Hz |
| `v_gt` | `[11×1]` | Mean locomotion speeds [mm/s]: peak at 37.5 Hz (~136.2 mm/s) |

The speed profile shows a sharp resonance peak near 37.5 Hz, consistent with the modal analysis results from the 2DOF and 6DOF folders. This file is the same experimental dataset used as the optimisation target in all three model formulations.

---

### `single_run.m`

**Purpose:** Standalone script that **runs a single simulation** with the best-known optimised parameters and produces a comparison plot against experimental data.

**Best-known parameters** (from optimisation log, RMS = 11.78 mm/s at iteration 30, evaluation 117):
```matlab
opt_coeff = [0.225, 0.800, 9936, 0.0300, 1.225]
%            mu_s   mu_c  alpha  d_KV   k_C1
```

**Simulation settings per frequency:**
| Parameter | Value |
|-----------|-------|
| `β_DE` | `2.47 × 10⁻⁸` F/m (electrostatic coefficient) |
| `u_max` | `β_DE × (3000 V)²` ≈ 0.222 N |
| `t_end` | 1 s |
| Steady-state window | `t ∈ [0.8, 1.0]` s |
| Solver tolerances | `AbsTol = 1e-5`, `RelTol = 1e-5` |

**Initial condition:** `q0 = [0; −0.0478; 0; 0; 1; 0]` (both bodies start at rest in slip mode; rear body offset by −47.8 mm from front).

**Velocity extraction:** The mean of `sol.x(idx, 3)` (front body velocity) over the steady-state window, converted to mm/s.

**Output plot:** Simulation trend (dashed black), hybrid simulation data points (blue circles), experimental data (red squares), with RMSE and NRMSE in the title.

---

### `opt_code.m`

**Purpose:** Full **parameter identification script** using `patternsearch` (derivative-free global optimiser) running on a **parallel background worker** via `parfeval`, with live progress polling in the command window.

**Parameter space [5 parameters]:**
| Index | Symbol | Bounds | Description |
|-------|--------|--------|-------------|
| 1 | `μ_s_fwd` | [0.10, 1.00] | Static friction coefficient |
| 2 | `μ_c_fwd` | [0.05, 0.80] | Kinetic friction coefficient |
| 3 | `α` | [200, 20000] | Stribeck transition sharpness [s²/m²] |
| 4 | `d_KV` | [0.005, 0.150] | Kelvin-Voigt damping coefficient |
| 5 | `k_C1` | [1.00, 1.70] | Yeoh C1 scaling factor |

**Starting point:** `toOpt0 = [0.60, 0.30, 2000, 0.030, 1.35]`

**Cost function:** RMS of `(v_sim − v_exp)` across all optimisation frequencies. Per-evaluation, prints a formatted table showing `f [Hz]`, `v_exp`, `v_sim`, and signed error for every frequency.

**Optimisation frequencies:** Starts from index 2 of `f_gt` (`f_ident = 2:length(f_gt)`), i.e. excludes the 15 Hz point.

**Background execution pattern:**
1. `parfeval` submits `run_opt` to a parallel pool worker — the main MATLAB thread is never blocked
2. A polling loop reads `f_job.Diary` every 5 seconds and prints new output to the command window incrementally
3. Results are saved to `.mat/obtained_res.mat` on the worker when finished
4. `Ctrl+C` stops only the polling loop; the worker continues unaffected
5. To cancel the optimisation: `cancel(f_job); delete(f_job)`

**Solver settings:**
```matlab
optimoptions('patternsearch',
    'MaxFunctionEvaluations', 1000,
    'MaxIterations',          300,
    'MeshTolerance',          1e-5,
    'StepTolerance',          1e-5)
```

**Results file `.mat/obtained_res.mat`** contains: `toOpt_opt`, `fval_opt` (final RMS), `v_opt` (simulated velocities), `f_use`, `v_use`.

---

## Quick Start

### 1 — Run a single simulation with best parameters
```matlab
addpath("fcn");
single_run
```
This loads all pre-saved `.mat` files, runs the hybrid simulation across all 11 frequencies, and displays the results plot.

### 2 — Run the background optimisation
```matlab
addpath("fcn");
opt_code
% Monitor progress in command window — Ctrl+C stops only polling
% Load results after completion:
load('.mat/obtained_res.mat')
```

### 3 — Simulate a single frequency manually
```matlab
addpath("fcn");
load("symbolic_fcn_final.mat", "J_f", "M_mat");
load("G_matrix.mat");
syms x1 x2 real

f       = 37.5;
beta_de = 2.47e-08;
u_max   = beta_de * (3e3)^2;
C       = [1.225*3.6174, 0.4328, -0.5692]*1e5;
Gg      = G_f(x1, x2, C);
G_fixed = matlabFunction(Gg, 'Vars', [x1, x2]);

[t_var, u] = input_sig(f, u_max, 1.0);
F   = griddedInterpolant(t_var, u, 'previous', 'nearest');
u_t = @(t) F(t)';

my_robot     = tensegrityRobot_twoMode();
my_robot.M   = M_mat;
my_robot.J   = J_f;
my_robot.G   = G_fixed;
my_robot.u_t = u_t;
my_robot.Fc  = [0.225; 0.800; 9936];
my_robot.D   = 0.030;
my_robot     = my_robot.init();

sol = my_robot.solve([0; -0.0478; 0; 0; 1; 0], [0, 1], [0, inf], ...
      HybridSolverConfig('AbsTol',1e-5,'RelTol',1e-5));

% Plot position of front body
figure; plot(sol.t, sol.x(:,1)*1000); xlabel('t [s]'); ylabel('x_1 [mm]');
```

---

## Dependencies

| Requirement | Notes |
|-------------|-------|
| MATLAB | R2021b or later |
| HybridSystem Toolbox | Required — provides `HybridSystem`, `HybridSolverConfig`, and the `solve` method |
| Optimization Toolbox | Required for `patternsearch` in `opt_code.m` |
| Parallel Computing Toolbox | Required for `parfeval` / `gcp()` in `opt_code.m` |
| Symbolic Math Toolbox | Required only if regenerating `symbolic_fcn_final.mat` or `G_matrix.mat` |

The call graph is:

```
single_run / opt_code
 ├── tensegrityRobot_twoMode   (HybridSystem subclass)
 │    └── computeDynamics
 │         ├── J_f(x1, x2)     ← from symbolic_fcn_final.mat
 │         ├── G_f(x1, x2)     ← from G_matrix.mat
 │         └── u_t(t)          ← from input_sig
 └── input_sig
```

---

## Key Differences from the Simulink-Based 2DOF and 6DOF Models

| Aspect | Simulink 2DOF / 6DOF | Hybrid 2DOF |
|--------|----------------------|-------------|
| Friction model | Smooth RegCoulomb (tanh approximation) | Exact hybrid stick/slip with discrete mode switching |
| Solver | `ode15s` via Simulink | HybridSolver (event-detection + flow/jump integration) |
| Simulation duration | 10 s (steady-state at 2 s) | 1 s (steady-state at 0.8 s) |
| DOF | 2 (translations only) or 6 (full planar) | 2 (translations only) + 2 discrete modes |
| Input signal | Sinusoidal voltage | Square-wave voltage |
| G and J computation | Symbolic, evaluated inside Simulink block | Pre-compiled function handles loaded from `.mat` |
| Optimiser | Bayesian optimisation (`bayesopt`) | Pattern search (`patternsearch`) on background worker |
| Backward friction | Asymmetric (separate μ_bwd) | Symmetric (single μ_s, μ_c) — backward motion triggers stick |
| Forward asymmetry | Via μ_fwd vs μ_bwd blend | Via stick/slip mode transition (ratchet is structural) |

---

## Notes

- `G_matrix.mat` stores `G_f` as a **parametric** handle `G_f(x1, x2, C)`. The step of specialising it to a fixed `C` with `matlabFunction` is required inside every simulation call — do not skip this step or the robot object will receive a handle with three arguments instead of two.
- The HybridSystem toolbox must be on the MATLAB path before any of these scripts will run. It is not a built-in toolbox and must be installed separately.
- The `fcn/` subdirectory is expected to exist and be added to the path via `addpath("fcn")` at the top of `single_run.m` and `opt_code.m`. If your folder layout differs, adjust the `addpath` call accordingly.
- The initial condition `s1 = s2 = 1` (both bodies in slip) is the recommended starting mode; initialising in stick (`s = 0`) may produce a transient artefact if the initial net force is below the static friction limit.
- The velocity threshold for slip→stick detection is `v_th = 1e-3 m/s = 1 mm/s`. This can be adjusted in `jumpMap` and `jumpSetIndicator` if the solver produces spurious mode switches near zero velocity.

---

---

# DEA Characterisation — Experimental Data Processing

## Overview

This folder contains the **experimental characterisation pipeline** for the Dielectric Elastomer Actuators (DEAs) used in the tensegrity robot. The scripts process raw force-displacement measurements acquired at different actuation frequencies and voltage levels, extract hysteresis cycles, compute a deterministic mean curve, and fit the **Yeoh hyperelastic model** to identify the material parameters `[C1, C2, C3]`.

The identified Yeoh coefficients serve as direct input to the elastic potential energy model used in all three locomotion simulation frameworks (2DOF, 6DOF, and Hybrid). The characterisation covers three excitation frequencies (0.1, 0.5, and 1 Hz) and two voltage conditions (High Voltage — HV, Low Voltage — LV), with six complete loading/unloading cycles per test, at a fixed DEA nominal length of 17 mm.

---

## Folder Structure

```
📁 (this folder)
├── curve_extraction.m               # Main script: data loading, cycle processing, and model fitting
├── processSingleHysteresisCycle.m   # Hysteresis cycle splitter and interpolator (per-cycle processing)
├── computeMeanHysteresis.m          # Deterministic mean curve computation across all cycles
├── fitAnalyticModel.m               # Nonlinear least-squares fit of the Yeoh force model
├── compute_force_de.m               # Symbolic computation of DEA force from Yeoh potential energy
├── divide_in_cycle.m                # Utility: splits a time series into individual loading cycles
└── exp/                             # Experimental TDMS data files
    ├── 0p1_HV_17mm_6cycles.tdms    # 0.1 Hz, High Voltage, 17 mm nominal length, 6 cycles
    ├── 0p1_LV_17mm_6cycles.tdms    # 0.1 Hz, Low Voltage
    ├── 0p5_HV_17mm_6cycles.tdms    # 0.5 Hz, High Voltage
    ├── 0p5_LV_17mm_6cycles.tdms    # 0.5 Hz, Low Voltage
    ├── 1_HV_17mm_6cycles.tdms      # 1 Hz, High Voltage
    └── 1_LV_17mm_6cycles.tdms      # 1 Hz, Low Voltage
```

---

## Experimental Data Format

All measurements are stored in **National Instruments TDMS** format and read with MATLAB's `tdmsread` function. Each file contains a single group (`step_1`) with the following synchronously sampled channels:

| Channel | Type | Description |
|---------|------|-------------|
| `Timestamp` | `uint32` | Sample timestamp [µs] |
| `Motor position` | `float32` | Actuator displacement [mm] |
| `Voltage` | `float32` | Applied voltage [V] |
| `Current` | `float32` | Measured current [A] |
| `Force` | `float32` | Primary load cell force [N] |
| `Force 2` | `float32` | Secondary load cell force [N] |
| `Laser` | `float32` | Laser displacement sensor [mm] |
| `C` | `float32` | LCR capacitance measurement [F] |
| `R` | `float32` | LCR resistance measurement [Ω] |
| `config_sensor` | `float32` | Sensor configuration flag |

The total number of samples per file scales inversely with frequency: ~61 700 samples at 0.1 Hz, ~13 700 at 0.5 Hz, and ~7 700 at 1 Hz, all covering 6 complete cycles.

**DEA geometry constants** used throughout the pipeline:

| Parameter | Symbol | Value |
|-----------|--------|-------|
| Natural length | `L1` | `23.5 × 10⁻³` m |
| Width | `L2` | `77.7 × 10⁻³` m |
| Thickness | `L3` | `0.05 × 10⁻³` m |
| Electrostatic coefficient | `β_DE` | `2.46 × 10⁻⁸` F/m |

---

## File Descriptions

### `curve_extraction.m`

**Purpose:** **Main characterisation script** — orchestrates the full pipeline from raw TDMS loading to Yeoh parameter identification and comparison plots. This is the primary entry point for the characterisation workflow.

**Workflow:**
1. Defines DEA geometry parameters (`L1`, `L2`, `L3`, `β_DE`)
2. Loads a selected TDMS file via `tdmsread`, extracts `Timestamp`, `Force`, and `Motor position`
3. Trims the time series to the exact duration of `n_cycles` complete cycles using the `Timestamp` channel
4. Applies sign conventions (negates force and displacement to match the tensile loading direction) and removes the initial offset
5. Converts motor displacement from mm to absolute stretch `λ = (L1 + Δ·10⁻³)/L1`
6. Calls `divide_in_cycle` to split the stretch and force arrays into a `[nCycles × nSamples]` matrix
7. Calls `processSingleHysteresisCycle` to extract and interpolate individual loading/unloading branches for each cycle
8. Calls `computeMeanHysteresis` to compute the deterministic mean curve across all cycles
9. Defines the symbolic DEA force model using `compute_force_de` and compiles it into a MATLAB function handle via `matlabFunction`
10. Calls `fitAnalyticModel` to identify the optimal Yeoh coefficients `[C1, C2, C3]` via nonlinear least squares
11. Generates comparison plots of the experimental mean curve vs. the fitted analytic model, both as a function of stretch and of absolute displacement

**Key hardcoded parameters:**
| Parameter | Default | Description |
|-----------|---------|-------------|
| `freq` | `0.1` | Excitation frequency of the loaded experiment [Hz] |
| `cycle` | `6` | Number of cycles to process |
| `exp_title` | `".exp/0p1_LV_17mm_6cycles.tdms"` | Path to the TDMS input file |
| `C0` | `[19; -2.5; 1.5] × 10⁴` | Initial guess for Yeoh coefficients |

To process a different test, update `freq`, `cycle`, and `exp_title` to match the desired file. The time trimming logic uses `find(raw_time == (1/freq)*cycle*1e6 + 1)` to locate the end-of-experiment sample index.

---

### `processSingleHysteresisCycle.m`

**Purpose:** Splits each raw loading cycle into its **loading (ascending) and unloading (descending) branches**, applies Savitzky-Golay smoothing to remove noise, re-sorts the branches into monotone sequences, and interpolates both onto a uniform grid for consistent cross-cycle comparison.

**Signature:**
```matlab
out = processSingleHysteresisCycle(X, F, nCycle, Npts, doPlot)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `X` | `[nCycle × nSamples]` displacement matrix (output of `divide_in_cycle`) |
| `F` | `[nCycle × nSamples]` force matrix |
| `nCycle` | Number of cycles |
| `Npts` | Number of representative interpolation points per branch |
| `doPlot` | `true` to generate a figure for each cycle |

**Processing steps per cycle:**
1. **Split at midpoint:** The first half of each cycle is taken as the loading branch (`xL`, `fL`), the second half as the unloading branch (`xU`, `fU`)
2. **Savitzky-Golay smoothing:** Applied with polynomial order 3 and window 11 to reduce high-frequency sensor noise while preserving the hysteresis loop shape
3. **Monotone sorting:** Loading branch sorted ascending; unloading branch sorted descending; duplicate `x` values removed with `unique`
4. **Common range:** The interpolation grid is restricted to the intersection of the loading and unloading displacement ranges
5. **Uniform interpolation:** Both branches resampled onto `Npts`-point uniform grids using `pchip` (shape-preserving cubic Hermite)

**Output struct `out(k)` per cycle `k`:**
| Field | Description |
|-------|-------------|
| `xL`, `fL` | Loading branch on uniform grid |
| `xU`, `fU` | Unloading branch on uniform grid |
| `x_cycle`, `f_cycle` | Full cycle (loading + unloading concatenated) |
| `x_common` | Common displacement grid (stored in `out(1)` only) |

---

### `computeMeanHysteresis.m`

**Purpose:** Computes a **deterministic mean hysteresis curve** by averaging force values across all cycles and both branches at each point of the common displacement grid.

**Signature:**
```matlab
meanCycle = computeMeanHysteresis(cycles_data)
```

**Input:** `cycles_data` — struct array returned by `processSingleHysteresisCycle`, one element per cycle.

**Algorithm:**
1. Retrieves the common displacement grid `x_common` from `cycles_data(1)`
2. For each grid point `i`, interpolates the loading and unloading force values of every cycle using `interp1` with linear extrapolation, then averages all `2·nCycles` values to obtain `f_mean(i)`
3. Computes individual per-branch stiffnesses `kL`, `kU` (linear fit slopes) for reference
4. Fits a global linear regression `f_fit = k·x + q` to the mean curve `f_mean` for a single-number stiffness summary

**Output struct `meanCycle`:**
| Field | Description |
|-------|-------------|
| `x` | Common displacement grid |
| `f` | Point-by-point mean force curve |
| `f_fit` | Linear fit of the mean curve |
| `k`, `q` | Slope and intercept of the linear fit |
| `kL`, `kU` | Mean loading and unloading branch stiffnesses |

The function also produces a plot showing all individual cycles (grey) overlaid with the computed mean curve (magenta), with the linear fit equation annotated in the figure.

---

### `fitAnalyticModel.m`

**Purpose:** Fits the **Yeoh hyperelastic force model** to the experimental mean curve using nonlinear least squares (`lsqnonlin`), returning the identified material parameters `[C1, C2, C3]`.

**Signature:**
```matlab
results = fitAnalyticModel(meanCycle, analyticForceFunc, C0)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `meanCycle` | Output struct of `computeMeanHysteresis` |
| `analyticForceFunc` | Function handle `f = func(l_DE, C)` — compiled output of `compute_force_de` |
| `C0` | `[3×1]` initial guess for `[C1, C2, C3]` |

**Optimisation setup:**
- Solver: `lsqnonlin` (nonlinear least squares)
- Lower bounds: `lb = [1e3; 1e3; 1e3]`
- Upper bounds: `ub = [1e6; 1e6; 1e6]`
- Tolerances: `FunctionTolerance = 1e-10`, `StepTolerance = 1e-10`
- Maximum iterations: 1000, maximum function evaluations: 3000

**Cost function:** Sum of squared residuals between the experimental mean force `b(i)` and the model prediction `F_DE(x_disp(i), C)` at each displacement point.

**Output struct `results`:**
| Field | Description |
|-------|-------------|
| `C` | Optimal Yeoh coefficients `[C1; C2; C3]` |
| `f_analytic` | Model force predictions at `x_disp` using `C` |
| `error` | Residuals `b − f_analytic` |
| `rmse` | Root mean square error |
| `r_squared` | Coefficient of determination R² |

The function prints a formatted identification report to the console and generates a two-panel comparison figure (experimental vs. analytic force, and residual error).

---

### `compute_force_de.m`

**Purpose:** Computes the **analytical DEA force** as the symbolic derivative of the Yeoh potential energy with respect to the DEA length, for use as the residual function inside `fitAnalyticModel`.

**Signature:**
```matlab
F_DE = compute_force_de(l_DE, C)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `l_DE` | Symbolic or numeric DEA current length [m] |
| `C` | `[3×1]` Yeoh coefficients `[C1; C2; C3]` |

**Yeoh model implementation:**

The reduced invariant for a uniaxial stretch is:
```
s = (l_DE² / L1²) + (2·L1 / l_DE) − 3
```

The Yeoh potential energy per actuator is:
```
V_DE = Σⱼ 2·L1·L2·L3·Cⱼ·sʲ   (j = 1, 2, 3)
```

The force is obtained by symbolic differentiation:
```
F_DE = ∂V_DE / ∂l_DE
```

The function uses MATLAB's `jacobian` for the symbolic derivative. The result is intended to be compiled into a numerical function handle via `matlabFunction` in `curve_extraction.m`:
```matlab
syms l_DE C1 C2 C3
F_DE_sym = compute_force_de(l_DE, [C1; C2; C3]);
F_DE     = matlabFunction(F_DE_sym, 'Vars', {l_DE, C});
```

The factor of `2` in the potential energy sum reflects the `m=4` actuator configuration used throughout this project (consistent with the locomotion models).

---

### `divide_in_cycle.m`

**Purpose:** Utility function that **splits a uniformly sampled time series** (displacement and force) into a matrix of individual cycles, assuming each cycle has the same number of samples.

**Signature:**
```matlab
[d, F] = divide_in_cycle(displ, force, max_cycle)
```

**Inputs:**
| Parameter | Description |
|-----------|-------------|
| `displ` | `[N×1]` displacement vector |
| `force` | `[N×1]` force vector |
| `max_cycle` | Number of complete cycles to extract |

**Output:** `d`, `F` — `[max_cycle × (N/max_cycle)]` matrices where each row `i` contains the samples belonging to the `i`-th cycle. The function assumes that `N` is exactly divisible by `max_cycle`; no remainder handling is performed.

This function is the first processing step after loading the TDMS data and converts the flat time-series arrays into a structured per-cycle representation required by `processSingleHysteresisCycle`.

---

## Quick Start

### 1 — Process a single experiment and identify Yeoh parameters
Open `curve_extraction.m`, set `freq`, `cycle`, and `exp_title` to point to the desired TDMS file, then run the script. The identified coefficients will be printed to the console and a comparison plot will be generated.

### 2 — Process a different voltage/frequency condition
```matlab
% Example: 0.5 Hz, High Voltage
freq      = 0.5;
cycle     = 6;
exp_title = ".exp/0p5_HV_17mm_6cycles.tdms";
% Then run curve_extraction.m as-is
```

### 3 — Use identified parameters in the locomotion models
Copy the `C_opt` values printed by `fitAnalyticModel` into the Yeoh coefficient vector of any locomotion model:
```matlab
% In 2DOF or Hybrid model:
C = C_opt';   % [1×3]

% In 6DOF model (requires [6×3] replication):
C = repmat(C_opt', 6, 1);
```

### 4 — Compute and evaluate the analytic force model manually
```matlab
syms l_DE C1 C2 C3
C_sym = [C1; C2; C3];
F_DE_sym = compute_force_de(l_DE, C_sym);
F_DE     = matlabFunction(F_DE_sym, 'Vars', {l_DE, [C1; C2; C3]});

C_opt = [3.6174; 0.4328; -0.5692] * 1e5;
l_test = linspace(20e-3, 30e-3, 100);
f_test = arrayfun(@(l) F_DE(l, C_opt), l_test);
plot(l_test*1e3, f_test); xlabel('l_{DE} [mm]'); ylabel('F_{DE} [N]');
```

---

## Dependencies

| Requirement | Notes |
|-------------|-------|
| MATLAB | R2021b or later |
| Symbolic Math Toolbox | Required for `jacobian` in `compute_force_de.m` and `matlabFunction` compilation |
| Optimization Toolbox | Required for `lsqnonlin` in `fitAnalyticModel.m` |
| `tdmsread` | Required to read `.tdms` files — available via the TDMS File Reader add-on or `MathWorks File Exchange` |

The call hierarchy from the main script:

```
curve_extraction
 ├── divide_in_cycle
 ├── processSingleHysteresisCycle
 ├── computeMeanHysteresis
 ├── compute_force_de          (symbolic)
 └── fitAnalyticModel
      └── compute_force_de     (via compiled function handle)
```

---

## Notes

- The sign convention applied in `curve_extraction.m` (negating both force and displacement) reflects the tensile loading direction of the characterisation test rig. If your setup uses a different sign convention, adjust the negation accordingly before calling `divide_in_cycle`.
- The `indstart = 2` offset at the beginning of the time trimming removes the first sample, which may contain a spurious zero or initialisation artefact from the data acquisition system.
- The initial Yeoh coefficient guess `C0 = [19; -2.5; 1.5]×10⁴` is tuned for the 0.1 Hz LV condition. For higher-frequency or HV experiments, the identified coefficients may differ due to viscous rate effects embedded in the quasi-static fit; a frequency-dependent correction or a viscoelastic extension of the Yeoh model may be needed for accuracy across all conditions.
- The lower bounds in `fitAnalyticModel` enforce `Cⱼ > 1e3` for all three coefficients. If a negative `C3` is physically expected (as in the values used in the locomotion models: `C = [3.6174, 0.4328, -0.5692]×10⁵`), the lower bound on `C3` must be relaxed to allow negative values (e.g. `lb = [1e3; -1e6; -1e6]`).
- Each `.tdms` file is accompanied by a `.tdms_index` sidecar file. Both must remain in the same directory for `tdmsread` to correctly parse the data structure.