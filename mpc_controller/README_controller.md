# MPC controller for the laparoscope plant

Visual predictive controller (Wang et al. Eq. 7) for the plant in `System_Model.slx`.
These files live in `mpc_controller/`. Keep MATLAB's current folder at the repo root and run `addpath("mpc_controller")` once per session. Don't `cd` into the subfolder: the files need `system_params.m`, `make_movement.m`, `visualize_plant.m` and the model from the root.

## Quick start
1. `check_plant_replica` checks that `plant_step.m` (a MATLAB copy of the Simulink plant) matches `System_Model`. It also prints where the Unit Delay must go when you close the loop in Simulink.
2. `run_mpc_demo` runs the closed loop on the lymph-node path L0 → L1 → L2 → L3 → L1, with a 10% link-length error in the plant and noise. It prints FoVSR, AVSS, motion and solve time, and plots the tool path in the image. It then animates each run with the robot arm and camera image using the repo's `visualize_plant`. Set `animate`, `anim_speed` and `video_dir` at the top of the script to choose which runs play, how fast, and whether to save `.mp4` files.

Develop and tune in the MATLAB loop (fast, easy Monte Carlo), then put the same `mpc_step` into Simulink.

## Files
| File | Role |
|---|---|
| `mpc_params.m` | controller settings, built on `system_params.m`; variants `tracking`, `tracking_fov`, `visibility` |
| `mpc_step.m` | one MPC step: estimate the disturbance, build the QP, call `quadprog` |
| `image_jacobian.m`, `interaction_matrix.m` | $J_s = L_s W J_r$, the same computation as the plant blocks |
| `plant_step.m` | MATLAB copy of the plant (Eq. 6 + joint update) |
| `perturb_robot.m` | true robot with each link length scaled by its own factor in $[0.9, 1.1]$ (Sec. IV-A) |
| `run_mpc_demo.m`, `check_plant_replica.m` | closed-loop demo, plant consistency check |
| `mpc_block.m` | wrapper for a Simulink MATLAB Function block |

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
| `tracking` | $I_2$ | $0.1 I_6$ | no | keeps the tool at the image center (Table II weights) |
| `tracking_fov` | $I_2$ | $0.1 I_6$ | $0.85r$ | same, with the constraint as a safety net (rarely active) |
| `visibility` | $0$ | $I_6$ | $0.85r$ | camera moves only when the tool reaches the safety circle |

Why `visibility` needs $Q = 0$: pixel errors are in the hundreds, so any $Q > 0$, even $10^{-6}$, still makes the camera follow the tool. The paper's "Classical VPC lets the tool leave" result comes from tracking a different target (a weighted mix of tool tips and a lymph node), and this single-feature plant has no such target.

## Expected results (Python copy, not MATLAB)
These come from a NumPy copy of this exact controller, using a standard-DH UR5 whose frames differ slightly from `loadrobot`. Treat them as a sanity reference.

| Run | FoVSR | max $\lVert s-s_c\rVert$ | motion $\sum\lVert\dot q\rVert^2\delta t$ |
|---|---|---|---|
| no control | 39% | 810 px | 0 |
| `tracking` | 100% | 10 px | 0.011 |
| `visibility` | 100% | 459 px | 0.004 |

FoVSR stayed at 100% with 30% link error and with 2 px measurement noise. With 2 px noise, the raw $\hat d$ makes `tracking` jittery (about 2.3× the motion). Setting `lambda = 0.3` brings that down to about 1.3× without hurting tracking.

## Closing the loop in Simulink
1. In a copy of `System_Model`, replace the `JOINT SPEEDS` inport with a MATLAB Function block (code in `mpc_block.m`) that takes `s(k)` and `q(k)` from the plant outputs.
2. Wire the controller output straight into the plant. The plant's `s(k)` output comes from its Unit Delay and `q(k)` from a forward-Euler integrator, so neither depends on the current $\dot q$ and there is no algebraic loop. `check_plant_replica` should confirm this by printing "aligned". Add a Unit Delay only if it reports the opposite.
   - If the replica doesn't match at all, check that `ur5.BaseName` is `"world"`. The plant's Get Transform block uses target `world`, while `image_jacobian` uses the robot's base.
3. Run `clear mpc_block` before every simulation (e.g. in the model's InitFcn) to reset the controller memory.
4. Only the surgeon input remains external, so the call in `run_simulations` becomes `setExternalInput([t_in, [d; zeros(1,2)]])`.

## Knobs
- **Horizons:** `Np`, `Nc`.
- **Weights:** `Q`, `R`.
- **Limits:** `qd_max` (default 0.2 rad/s, our choice). `system_params` leaves the joint and speed limits empty.
- **FoV:** `r_safe`, `n_poly`, `rho`.
- **Disturbance filter:** `lambda`.

## For DeePC later
Keep the cost, constraints and `quadprog` call. Only section 3 of `mpc_step` changes: the predicted outputs come from the Hankel matrices of recorded $(\dot q, s)$ data instead of $S_x + S_u U$.

## Status
The MATLAB files have not been run, because MATLAB was not available where they were written. The design, matrices and tuning were checked in the Python copy. A separate line-by-line review against the Simulink blocks and the MATLAB documentation found no errors in API use, matrix sizes or the move-blocking matrix. Still, expect the odd small fix on the first run.
