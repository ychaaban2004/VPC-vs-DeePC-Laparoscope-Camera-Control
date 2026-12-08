function P = mpc_params(variant)
%MPC_PARAMS  Controller settings, built on top of the shared system_params.m.
%
%   P = mpc_params()               % "tracking"   (default)
%   P = mpc_params("tracking")     % Eq. 7, s_d = image centre, no FoV constraint
%   P = mpc_params("tracking_fov") % Eq. 7 + FoV constraint (polygon of Eq. 8)
%   P = mpc_params("visibility")   % no tracking term (Q = 0): camera moves only to keep
%                                  % the tool inside a safety circle r_safe < r
%
%   Plant values (dt, intrinsics, depth, FoV, nominal UR5 + camera body) come from
%   system_params.m so plant and controller share one source. Values marked
%   "our choice" are not in Wang et al.

arguments
    variant (1,1) string {mustBeMember(variant, ["tracking", "tracking_fov", "visibility"])} = "tracking"
end

system_params;    % runs in this function's workspace: dt, ur5, fx, fy, u0, v0, depth, s_c, r, Bd, q0, s0, ...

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

%% ---- horizons (Wang Table II) ----
P.Np = 10;                    % prediction horizon
P.Nc = 5;                     % control horizon; the last input is held for steps Nc..Np-1

%% ---- limits (Eq. 7). system_params leaves them empty, so defaults are our choice ----
P.q_min  = pick(q_min,  -2*pi*ones(6,1));   % UR5 joint range is +-360 deg
P.q_max  = pick(q_max,   2*pi*ones(6,1));
P.qd_max = pick(qdot_max, 0.2*ones(6,1));   % [rad/s] our choice, far below the UR5's pi rad/s:
                                            % 0.1 rad/s already moves the image ~1000 px/s
if ~isempty(qdot_min), assert(all(abs(qdot_min(:) + P.qd_max) < 1e-12), 'Only symmetric speed limits are supported.'); end

%% ---- cost and constraints per variant ----
P.s_d     = P.s_c;            % tracking target = image centre (our choice; the paper's s_d is a
                              % weighted mix of tool tips and a lymph node, which this plant does not have)
switch variant
    case "tracking"           % Wang Eq. 7, Table II weights
        P.Q = eye(2);  P.R = 0.1*eye(6);  P.use_fov = false;  P.r_safe = P.r;
    case "tracking_fov"       % Eq. 7 + FoV constraint (VisionSafe VPC without the CBF form)
        P.Q = eye(2);  P.R = 0.1*eye(6);  P.use_fov = true;   P.r_safe = 0.85*P.r;
    case "visibility"         % our choice: minimum camera motion subject to visibility
        P.Q = zeros(2); P.R = eye(6);     P.use_fov = true;   P.r_safe = 0.85*P.r;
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
P.qp_opts = optimoptions('quadprog', 'Display', 'off', 'Algorithm', 'interior-point-convex');
end

function v = pick(v, default)
if isempty(v), v = default; else, v = v(:); end
end
