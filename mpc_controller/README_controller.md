# MPC controller for the laparoscope plant

Visual predictive controller (Wang et al. Eq. 7) for the plant in `System_Model.slx`.
These files live in `mpc_controller/`. The two run scripts add the repo folders (`System/`, `Simulation_Helpers/`, `DeePC_Controller/` and this folder) to the path themselves, so you can run them from anywhere. If you call the other functions directly, run `addpath("mpc_controller", "System", "Simulation_Helpers", "DeePC_Controller")` from the repo root first.

## Quick start
`run_mpc_demo` runs the controller inside `System_Model.slx` on the lymph-node path L0 → L1 → L2 → L3 → L1.
- **Plant uncertainty** comes from `system_params`: `ur5_plant` (every link 10% longer) and `depth_plant` (0.04 m against the controller's 0.08 m). There is also process noise, and optional measurement noise.
- It prints FoVSR, AVSS, motion, solve time and QP failures, and plots the tool path in the image.
- It then animates each run with the robot arm and camera image, using the repo's `visualize_plant`.
- **Settings at the top of the script:** `variants`, `w_std` (process noise), `v_std` (measurement noise), `random_pert`, `animate`, `anim_speed`, `video_dir`.

`run_noise_sweep` repeats the closed loop over several noise levels and seeds, without animation. It prints a results table, saves `noise_sweep_results.csv` and plots each metric against the noise level. The settings are at the top.

**Noise variable names.** The model's InitFcn runs `system_params` in the base workspace before every simulation. That resets any base variable with the same name, including `sigma_w`, `sigma_meas` and `noise_seed`. So the scripts keep their settings under other names (`w_std`, `v_std`) and pass them to the model with `SimulationInput.setVariable`, which takes precedence for that run.

It needs the one-time edits to `System_Model.slx` and `system_params.m` below.

## Where the parameters live
- **`system_params.m`** holds the plant and the nominal model. The plant uses `ur5_plant` and `depth_plant`; the controller uses `ur5` and `depth`.
- **`controller_params.m`** holds the values shared by MPC and DeePC: `Np`, `s_d`, `Q`, `R`, and the joint and speed limits.
- **`mpc_params.m`** reads both, and adds only MPC-specific settings: `Nc`, the variants, the FoV polygon, `rho`, `lambda` and the solver options.

## One-time edits to `system_params.m`
Add at the end. These defaults keep the model in open loop, so `run_simulation` and DeePC data collection behave exactly as before:

```matlab
%% Closed-loop options (defaults = open loop, no noise)
use_controller = 0;      % 1: Controller block drives the arm; 0: JOINT SPEEDS inport does
sigma_w        = 0;      % process noise std [px/step], added to d_res (Eq. 6 w_k)
sigma_meas     = 0;      % measurement noise std on the s the controller sees [px]
noise_seed     = 0;
```

## One-time edits to `System_Model.slx`
1. **InitFcn:** Modeling → Model Settings → Model Properties → Callbacks → InitFcn. Change `system_params;` to `system_params; clear mpc_block deepc_block`. This resets both controllers' memory before every simulation. It must not go in `system_params.m`, because `mpc_params` runs that script from inside `mpc_block`.
2. **Controller block:** add a MATLAB Function block named `Controller` with this code (`use_controller`: 0 = none, 1 = MPC, 2 = DeePC):
   ```matlab
   function qd = Controller(s, q, use_controller)
   coder.extrinsic('mpc_block', 'deepc_block');
   qd = zeros(6, 1);
   if use_controller == 1
       qd = mpc_block(s, q);
   elseif use_controller == 2
       qd = deepc_block(s, q);
   end
   ```
   In the block's Symbols pane, set the scope of `use_controller` to **Parameter**, so it reads the workspace variable instead of becoming an input port.
3. **Sum of the two speed sources:** add a Sum block (`++`) in front of the integrator and IMAGE UPDATE.
   - Input 1: the existing `JOINT SPEEDS (q̇(k))` inport.
   - Input 2: the `Controller` output.

   Connect the Sum output to everything the JOINT SPEEDS inport fed before: the **JOINT ANGLES COMPUTATION** integrator and input 2 (`q_dot`) of **IMAGE UPDATE**.

   No Switch or Constant block is needed. With `use_controller = 0` the Controller outputs zeros, so the Sum passes the external speeds (open loop, as before). In closed-loop runs, `run_mpc_demo` feeds zeros to the JOINT SPEEDS inport, so the Sum passes the controller's speeds.
4. **Controller inputs:**
   - `q`: the output of JOINT ANGLES COMPUTATION, the same signal that goes to the `q(k)` outport.
   - `s`: the output of the UNIT DELAY plus measurement noise. Add a Random Number block (Mean `[0;0]`, Variance `sigma_meas^2`, Seed `noise_seed`, Sample time `dt`) and a Sum block (`++`). The `s(k)` outport stays wired to the UNIT DELAY directly, so the logged $s$ is the true one.
5. **Process noise:** add a second Random Number block (Mean `[0;0]`, Variance `sigma_w^2`, Seed `noise_seed+1`, Sample time `dt`) and a Sum block between the `Surgeon Movement (d_res)` inport and input 3 of IMAGE UPDATE. IMAGE UPDATE computes $B_d(d_\text{res} + w_k)$, so this is exactly where Eq. 6 puts $w$. Leave `w_k = [0; 0]`.
6. **Model error:** already done in the repo. ARM JACOBIAN's Get Jacobian and Get Transform use `ur5_plant`, and INTERACTION MATRIX uses `depth_plant`.
7. **Log the applied speeds:** add an Outport 3 named `qd`, fed from the **Reshape** output (the controller's command), not from the speed Sum. Fed from the Sum, it would pass inport 1 straight through to an output and create an algebraic loop in `DeePC_Model`. Outports 1 and 2 keep their numbers, so `run_simulation` and `simulate_plant` are unaffected.

**No algebraic loop.** The plant's `s` comes from its Unit Delay and `q` from its integrator, so neither depends on the current $\dot q$.

**How the demo uses it.** `run_mpc_demo` sets `use_controller`, `ur5_plant`, `sigma_w`, `sigma_meas` and `noise_seed` with `SimulationInput.setVariable`. That overrides the `system_params` defaults for that run only. It feeds zeros to the JOINT SPEEDS inport and sets `mpc_variant` in the base workspace for `mpc_block`.

## Files
| File | Role |
|---|---|
| `mpc_params.m` | controller settings, built on `system_params.m`; variants `tracking`, `tracking_fov`, `visibility` |
| `mpc_step.m` | one MPC step: estimate the disturbance, build the QP, call `quadprog` |
| `image_jacobian.m`, `interaction_matrix.m` | the controller's prediction model: $J_s = L_s W J_r$ with the nominal robot |
| `mpc_block.m` | called by the Controller block in `System_Model`; `mpc_block()` returns the per-step log after a run |
| `perturb_robot.m` | optional random plant robot: each link length scaled by its own factor in $[1-p, 1+p]$. Used when `random_pert` is set in the demo; otherwise the plant uses `system_params`' `ur5_plant` |
| `run_mpc_demo.m` | the closed-loop demo; variants `none`, `tracking`, `tracking_fov`, `visibility`, `deepc` |
| `run_noise_sweep.m` | the noise experiment; add `"deepc"` to `variants` for the comparison |
| `get_deepc_controller.m` | trains DeePC with `deepc_build.m` (or reuses `D`) and puts `D` in the base workspace for `deepc_block`; also checks that the Controller block and InitFcn know about DeePC |

## What the controller solves at every step
Prediction model: Eq. 6 without the unknown terms. $J_s$ is evaluated once at the current $(q_k, s_k)$ and held over the horizon, so the problem is a QP:

$$
\hat s_{k+i+1} = \hat s_{k+i} + \delta t\, J_s(q_k, s_k)\,\dot q_{k+i} + \hat d_k, \qquad
\hat q_{k+i+1} = \hat q_{k+i} + \delta t\,\dot q_{k+i}
$$

Disturbance estimate (offset-free MPC). This is the surgeon's motion plus model error, and it is the same quantity as the GPR target in Eq. 10:

$$
\hat d_k = s_k - s_{k-1} - \delta t\, J_{s,k-1}\,\dot q_{k-1}
$$

Optimization problem (Eq. 7, plus the Eq. 8 FoV constraint as a polygon):

$$
\begin{aligned}
\min_{\dot q,\ \epsilon \ge 0}\quad & \sum_{i=1}^{N_p} (\hat s_{k+i}-s_d)^\top Q\,(\hat s_{k+i}-s_d) + \sum_{j=0}^{N_c-1}\dot q_{k+j}^\top R\,\dot q_{k+j} + \rho\sum_i(\epsilon_i^2+\epsilon_i)\\
\text{s.t.}\quad & q_{\min} \le \hat q_{k+i} \le q_{\max}, \qquad |\dot q_{k+j}| \le \dot q_{\max}\\
& n_m^\top(\hat s_{k+i}-s_c) \le r_{\text{safe}}\cos(\pi/16) + \epsilon_i \quad (\text{16-sided polygon inside the circle})
\end{aligned}
$$

The last input is held for steps $N_c \dots N_p-1$. Only the first input is applied.

## Variants
| Variant | $Q$ | $R$ | FoV constraint | Behavior |
|---|---|---|---|---|
| `tracking` | `Q` from `controller_params` | `R` from `controller_params` | no | keeps the tool near the image center |
| `tracking_fov` | `Q` from `controller_params` | `R` from `controller_params` | $0.85r$ | same, with the constraint as a safety net |
| `visibility` | $0$ | $I_6$ | $0.85r$ | camera moves only when the tool reaches the safety circle |

**Recommended: set `R = 1e7*eye(6)` in `controller_params.m`.** Table II's $0.1 I_6$ has two problems with this plant.
- **Conditioning.** The UR5 has 6 joints but only 2 image outputs, so 20 of the 30 input directions get curvature from $R$ alone. At $R = 0.1$ the QP's condition number is about $2\times10^8$, and `quadprog` failed on 16 steps of `tracking_fov`.
- **Robustness to the depth mismatch.** With $Q = I$ and small $R$, the controller removes almost the whole image error in one step. The plant's `depth_plant = 0.04` against the controller's 0.08 makes the real image gain up to 2× the predicted one, so every correction overshoots. In the Python prototype, $R$ = 0.1 to $10^5$ all oscillated: joint 1 reversed direction on ~580 of 590 steps, the speeds sat at the 0.2 rad/s limit, and the mean error was ~150 px. Turning off the disturbance estimate didn't fix it. $R = 10^7$ is stable and smooth: mean error 28 px with the mismatched plant, 52 px with a matched one. $R = 10^8$ is too sluggish (97.7% in view with a matched plant).

The large number reflects the units: pixel errors squared against joint speeds in rad/s squared. Re-tune if `depth_plant` changes.

**Why `visibility` needs $Q = 0$.** Pixel errors are in the hundreds, so any $Q > 0$, even $10^{-6}$, still makes the camera follow the tool. The paper's "Classical VPC lets the tool leave" result comes from tracking a different target (a weighted mix of tool tips and a lymph node), and this single-feature plant has no such target.

## Expected results (Python prototype, not MATLAB)
These come from a NumPy prototype of this controller and plant, using a standard-DH UR5 whose frames differ slightly from `loadrobot`. Treat them as a sanity reference.

With the repo's current plant (every link +10%, `depth_plant = 0.04`):

| Run | FoVSR | max $\lVert s-s_c\rVert$ | mean $\lVert s-s_c\rVert$ | motion $\sum\lVert\dot q\rVert^2\delta t$ |
|---|---|---|---|---|
| no control | 39% | 810 px | n/a | 0 |
| `tracking`, $R = 10^7$ | 100% | 41 px | 28 px | 0.002 |
| `tracking`, $R = 10$ | 100% | 247 px | 150 px | 4.7 (oscillates) |
| `visibility` | 100% | 461 px | 387 px | 0.002 |

With a matched plant (`depth_plant = depth`) and the earlier random ±10% links, `tracking` with $R = 10$ held the tool within 10 px. FoVSR also stayed at 100% with 30% link error and with 2 px measurement noise. With 2 px noise, the raw $\hat d$ makes `tracking` jittery (about 2.3× the motion), and `lambda = 0.3` brings that down to about 1.3×.

## Knobs
- **Horizons:** `Np`, `Nc`.
- **Weights:** `Q`, `R`.
- **Limits:** `qd_max` (default 0.2 rad/s, our choice). `system_params` leaves the joint and speed limits empty.
- **FoV:** `r_safe`, `n_poly`, `rho`.
- **Disturbance filter:** `lambda`.

## Running DeePC through the same block
`use_controller = 2` makes the Controller block call the partner's `deepc_block`, so DeePC gets the same plant, timing, surgeon path and noise (same seeds) as MPC, and the same metrics.
- `deepc_block` reads the trained controller `D` from the base workspace. `get_deepc_controller()` creates it by running `deepc_build.m` inside a function, so that script's `clear` can't wipe your workspace. The scripts call it automatically when `"deepc"` is in `variants`.
- `D` is reused while it stays in the workspace (the scripts start with `clearvars -except D`). After any plant change, run `find_n.m`, then `get_deepc_controller(Rebuild=true)` or `clear D`.
- Training runs `System_Model` in open loop (`use_controller = 0` from `system_params`), so the controllers stay silent while data is recorded.
- `deepc_step` stops the simulation with an error if its QP fails, whereas MPC falls back to its previous plan. DeePC's solve time isn't logged (shown as NaN).

## Status
These files have not been run, because MATLAB was not available where they were written. The controller design was checked in the Python prototype and reviewed line by line against the MATLAB documentation. The model edits above were written against the block names, ports and parameters read from `System_Model.slx`. Expect the odd small fix on the first run.
