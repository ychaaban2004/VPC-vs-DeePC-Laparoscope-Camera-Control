%% controller_params.m — values shared by both controllers (MPC and DeePC), not used by the plant
% Run system_params first (s_d needs s_c), then this file.
% Values match the "tracking" variant in mpc_controller/mpc_params.m, so the comparison is fair.

%% Horizon
Np = 10;                      % prediction horizon [steps]. Source: Wang Table II. DeePC: T_fut = Np
                              % (the MPC's control horizon Nc = 5 stays in mpc_params: DeePC plans all Np moves)

%% Cost (Eq. 7)
s_d = s_c(:);                 % [px] 2x1 target = image centre. Source: our choice (paper gives no value for its simulation)
Q   = eye(2);                 % weight on tip error s - s_d. Source: Wang Table II
R   = 0.1*eye(6);             % weight on joint speeds. Source: Wang Table II

%% Joint limits (Eq. 7 constraints — enforced by the CONTROLLER, not the plant)
q_max    =  2*pi*ones(6,1);   % [rad]   6x1. Source: UR5 joint range is +-360 deg
q_min    = -q_max;            % [rad]   6x1
qdot_max =  0.2*ones(6,1);    % [rad/s] 6x1. Source: our choice (MPC value), far below the UR5's pi rad/s
qdot_min = -qdot_max;         % [rad/s] 6x1. The MPC only supports symmetric speed limits
