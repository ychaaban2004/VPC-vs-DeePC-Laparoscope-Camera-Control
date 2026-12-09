# MPC vs DeePC for Laparoscope Camera Control

A robot arm (UR5) holds a surgical camera. The surgeon moves the scissors, and the controller moves the arm to keep the scissor tip at the centre of the image. We compare two controllers on the same Simulink plant: MPC (uses a model) and DeePC (uses recorded data).

## Before you start
- MATLAB R2026b with Simulink, Robotics System Toolbox and Optimization Toolbox.
- Open this folder in MATLAB and run the commands below from here.

## 1. No controller
```matlab
run_simulation
```
Moves the arm and the scissors with preset motions and shows the animation. Nothing tries to keep the scissors in view. Use it to see how the system behaves on its own.

Change `trial` at the top of the script to `"surgeon"`, `"robot"` or `"both"` to choose what moves.

## 2. DeePC controller
```matlab
run_deepc
```
1. Records data by moving the arm slightly at random, and builds the controller from it.
2. Moves the scissors along the surgeon's path.
3. At every step, the plant sends the tip pixel and joint angles to DeePC, and DeePC sends back joint speeds.
4. Prints the scores, then shows the plots and the animation.

If you change the plant, first run `run DeePC_Controller/find_n.m`. It finds the number of states from data and saves it in `controller_params.m`.

## 3. MPC controller (coming, on the `controller` branch)
Once it is merged:
```matlab
addpath("System", "DeePC_Controller", "Simulation_Helpers", "mpc_controller")
run_mpc_demo
```
Moves the scissors along the surgeon's path while the MPC drives the arm. The MPC predicts with the robot and camera equations, using the nominal arm and depth, so its model is slightly wrong on purpose. It compares no control, `tracking` (keeps the tip at the centre) and `visibility` (moves only when the tip gets close to the edge of the view).

For a fair comparison, MPC and DeePC must use the same `R` in `controller_params.m`.

## Folders
| Folder | What is in it |
|---|---|
| `System/` | The plant (`System_Model.slx`) and its parameters |
| `DeePC_Controller/` | The DeePC controller, its Simulink model, and `controller_params.m` (shared with the MPC) |
| `Simulation_Helpers/` | Surgeon path, animation, and a function that runs the plant |
| `Technical_Docs/` | Notes on the plant and the camera frame conversion |

If Simulink shows a port size error, run `bdclose all` and try again. It closes open models without saving.
