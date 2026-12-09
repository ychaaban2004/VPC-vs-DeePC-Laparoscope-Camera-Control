%% controller_params.m — controller values, not used by the plant
% Run system_params first (s_d needs s_c), then this file.

%% ===== SHARED WITH THE MPC (same values as its "tracking" variant, so the comparison is fair) =====

%% Horizon
Np = 10;                      % prediction horizon [steps]. Source: Wang Table II. DeePC: T_fut = Np
                              % (the MPC's control horizon Nc = 5 stays in mpc_params: DeePC plans all Np moves)

%% Cost (Eq. 7)
s_d = s_c(:);                 % [px] 2x1 target = image centre. Source: our choice (paper gives no value for its simulation)
Q   = eye(2);                 % weight on tip error s - s_d. Source: Wang Table II
R   = 1e7*eye(6);             % weight on joint speeds, our choice. Table II's 0.1 oscillates against depth_plant; see mpc_controller/README_controller.md

%% Joint limits (Eq. 7 constraints — enforced by the CONTROLLER, not the plant)
q_max    =  2*pi*ones(6,1);   % [rad]   6x1. Source: UR5 joint range is +-360 deg
q_min    = -q_max;            % [rad]   6x1
qdot_max =  0.2*ones(6,1);    % [rad/s] 6x1. Source: our choice (MPC value), far below the UR5's pi rad/s
qdot_min = -qdot_max;         % [rad/s] 6x1. The MPC only supports symmetric speed limits

%% ===== DeePC ONLY (recipe: professor's whiteboard) =====

%% Signals
m = 6;                        % inputs:  u = 6 joint speeds
p = 8;                        % outputs: y = [tip pixel s (2); joint angles q (6)]
M = [eye(2) zeros(2,6)];      % picks the tip pixel out of y: s = M*y

%% Number of states
n_min = 2;                    % smallest n we look for. Source: board
n_max = 12;                   % largest n we look for.  Source: board
n = 6;                        % number of states. WRITTEN BY find_n.m, do not edit by hand

%% Window lengths [steps] (all follow from n)
T_fut  = Np;                  % future part
L      = T_fut*m + n;         % total window, L = 10*m + n. Source: board
T_past = L - T_fut;           % past part = the rest of the window

%% Data collection
T_min   = (m+1)*L + n - 1;    % least data allowed. Source: board
T_data  = 1000;               % recorded steps (33 s). Our choice: above T_min, so the regularizer has spare columns
sigma_u = 0.001;              % [rad/s] std of the Gaussian joint speeds. Our choice: small, so the arm stays near q0
seed    = 1;                  % same random data every run

%% Regularizer lambda_2*||(I - Pi)*g||^2
lambda_2 = 1e8;               % high = only honest mixes of the data. Our choice
