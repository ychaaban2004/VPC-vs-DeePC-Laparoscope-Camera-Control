function P = mpc_params(variant)
%MPC_PARAMS  Controller settings, built on top of the shared system_params.m.
%
%   P = mpc_params()               % "tracking"   (default)
%   P = mpc_params("tracking")     % Eq. 7, s_d = image centre, no FoV constraint
%   P = mpc_params("tracking_fov") % Eq. 7 + FoV constraint (polygon of Eq. 8)
%   P = mpc_params("visibility")   % no tracking term (Q = 0): camera moves only to keep
%                                  % the tool inside a safety circle r_safe < r
%
%   Plant values (dt, intrinsics, nominal depth, FoV, nominal UR5 + camera body) come from
%   system_params.m. Values shared by MPC and DeePC (Np, s_d, Q, R, joint and speed limits)
%   come from controller_params.m. Only MPC-specific settings live here. Values marked
%   "our choice" are not in Wang et al.
%
%   The controller deliberately uses the NOMINAL model (ur5, depth). The plant uses
%   ur5_plant and depth_plant from system_params; the difference is the model uncertainty.

arguments
    variant (1,1) string {mustBeMember(variant, ["tracking", "tracking_fov", "visibility"])} = "tracking"
end

system_params;        % runs in this function's workspace: dt, ur5, fx, fy, u0, v0, depth, s_c, r, Bd, q0, s0, ...
controller_params;    % shared controller values: Np, s_d, Q, R, q_min, q_max, qdot_min, qdot_max

%% ---- shared plant values (the controller's NOMINAL model) ----
P.variant  = variant;
P.dt       = dt;
P.robot    = ur5;             % nominal UR5 + "camera" body (controller never sees the perturbed one)
P.cam_body = "camera";
P.fx = fx;  P.fy = fy;  P.u0 = u0;  P.v0 = v0;
P.depth    = depth;
P.Bd       = Bd;
P.s_c      = s_c(:);
P.r        = r;
P.q0       = q0(:);
P.s0       = s0(:);
P.img_w    = img_w;           % image size, used only for plots and the robot animation
P.img_h    = img_h;

%% ---- horizons ----
P.Np = Np;                    % prediction horizon (controller_params; Wang Table II)
P.Nc = 5;                     % control horizon (MPC only; Table II); the last input is held for steps Nc..Np-1

%% ---- limits (Eq. 7), shared with DeePC via controller_params ----
P.q_min  = q_min(:);
P.q_max  = q_max(:);
P.qd_max = qdot_max(:);
assert(all(abs(qdot_min(:) + P.qd_max) < 1e-12), 'Only symmetric speed limits are supported.');

%% ---- cost and constraints per variant ----
P.s_d = s_d(:);               % tracking target (controller_params: image centre)
switch variant
    case "tracking"           % Wang Eq. 7 with the shared Q, R from controller_params
        P.Q = Q;  P.R = R;            P.use_fov = false;  P.r_safe = P.r;
    case "tracking_fov"       % Eq. 7 + FoV constraint (VisionSafe VPC without the CBF form)
        P.Q = Q;  P.R = R;            P.use_fov = true;   P.r_safe = 0.85*P.r;
    case "visibility"         % our choice: minimum camera motion subject to visibility
        P.Q = zeros(2); P.R = eye(6); P.use_fov = true;   P.r_safe = 0.85*P.r;
end

%% ---- FoV circle (Eq. 8) approximated by an inscribed polygon -> stays a QP ----
P.n_poly = 16;                                    % our choice: 16 sides lose < 2% of the radius
th       = 2*pi*(0:P.n_poly-1)'/P.n_poly;
P.Nf     = [cos(th), sin(th)];                    % facet normals
P.b_poly = P.r_safe*cos(pi/P.n_poly);             % apothem: polygon lies inside the circle
P.rho    = 1e4;                                   % slack penalty (soft constraint, keeps the QP feasible)

%% ---- disturbance estimate (offset-free MPC) ----
P.lambda = 1.0;     % filter on dhat: 1 = raw estimate, smaller = smoother (use ~0.3 with noisy s)

%% ---- move blocking: M(i,j) = how many of the first i steps use input block j ----
P.M = zeros(P.Np, P.Nc);
for i = 1:P.Np
    for j = 1:P.Nc
        if j < P.Nc, P.M(i,j) = double(j <= i);
        else,        P.M(i,j) = max(0, i - P.Nc + 1);
        end
    end
end

%% ---- solver ----
P.qp_opts = optimoptions('quadprog', 'Display', 'off', 'Algorithm', 'interior-point-convex', ...
                         'MaxIterations', 500);   % default 200; headroom for harder steps
end
