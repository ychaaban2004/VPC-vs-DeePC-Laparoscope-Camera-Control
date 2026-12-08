%% RUN_MPC_DEMO  Closed loop: MPC + MATLAB copy of the plant on the lymph-node path.
% Compares: no control, "tracking", "visibility" (and optionally "tracking_fov").
% Uncertainty (Wang Sec. IV-A): plant robot with 10% link-length error, noise w ~ N(0, 0.001^2).
% Ends by animating the robot arm and camera image with the repo's visualize_plant.
% Run from the repo root (needs system_params.m, make_movement.m, visualize_plant.m),
% after  addpath("mpc_controller").
clear; close all; clc;

variants   = ["none", "tracking", "visibility"];
pert       = 0.10;      % link-length error of the true robot
seed       = 1;
sigma_w    = 0.001;     % process noise std in Eq. 6 (paper value; px here)
sigma_meas = 0;         % optional measurement noise on s [px]; try 2

animate    = ["none", "tracking", "visibility"];   % which runs to animate; [] = skip the animation
anim_step  = 3;         % draw every 3rd sample (smaller = smoother, slower)
anim_speed = 2;         % playback speed: 1 = real time, 2 = twice as fast
video_dir  = "";        % e.g. "videos" to also save one .mp4 per animated run

P0 = mpc_params("tracking");
rng(seed);
robot_true = perturb_robot(P0.robot, pert);

%% surgeon path (same as run_plant_demo.m)
L0 = [960 540]; L1 = [1650 150]; L2 = [300 950]; L3 = [250 150];
d = make_movement([L0; L1; L2; L3; L1], 300, P0.dt, Hold = 1);
d = [d; zeros(round(1/P0.dt), 2)];                 % 1 s with the scissors still at the end
N = size(d, 1);

res = struct([]);
for v = 1:numel(variants)
    name = variants(v);
    if name == "none", P = P0; else, P = mpc_params(name); end
    rng(seed + 100);                               % same noise sequence for every variant
    s = P.s0;  q = P.q0;  st = [];
    S = zeros(2, N+1);  S(:,1) = s;  Qh = zeros(6, N+1);  Qh(:,1) = q;
    U = zeros(6, N);  tsolve = zeros(1, N);  flag = ones(1, N);
    for k = 1:N
        s_meas = s + sigma_meas*randn(2,1);
        if name == "none"
            qd = zeros(6,1);
        else
            t0 = tic;
            [qd, st, info] = mpc_step(s_meas, q, st, P);
            tsolve(k) = toc(t0);  flag(k) = info.exitflag;
        end
        [s, q] = plant_step(s, q, qd, d(k,:), sigma_w*randn(2,1), robot_true, P);
        S(:,k+1) = s;  Qh(:,k+1) = q;  U(:,k) = qd;
    end
    dist = vecnorm(S - P0.s_c, 2, 1);
    res(v).name   = name;  res(v).S = S;  res(v).Q = Qh;  res(v).U = U;  res(v).dist = dist;
    res(v).fovsr  = 100*mean(dist <= P0.r);                      % FoV success rate
    res(v).avss   = mean(max(0, dist/P0.r - 1));                 % Eq. 22
    res(v).motion = sum(U.^2, 'all')*P0.dt;                      % MAC proxy (Eq. 24 with M = I)
    fprintf('%-12s FoVSR %6.2f %%  AVSS %.4f  max|s-s_c| %4.0f px  motion %.4f  solve %4.1f ms (max %4.1f)  QP fails %d\n', ...
            name, res(v).fovsr, res(v).avss, max(dist), res(v).motion, 1e3*mean(tsolve), 1e3*max(tsolve), sum(flag <= 0));
end

%% plots
t = (0:N)*P0.dt;
figure('Name', 'Image plane', 'Color', 'w'); hold on; axis equal; set(gca, 'YDir', 'reverse');
rectangle('Position', [0 0 1920 1080], 'EdgeColor', [.6 .6 .6]);
th = linspace(0, 2*pi, 200);
plot(P0.s_c(1) + P0.r*cos(th), P0.s_c(2) + P0.r*sin(th), 'k--');
plot(P0.s_c(1) + 0.85*P0.r*cos(th), P0.s_c(2) + 0.85*P0.r*sin(th), 'k:');
for v = 1:numel(res), plot(res(v).S(1,:), res(v).S(2,:), 'LineWidth', 1.2); end
legend(["FoV r", "safety 0.85r", res.name], 'Location', 'eastoutside');   % rectangle has no legend entry
xlabel('u [px]'); ylabel('v [px]'); title('Tool tip in the image');

figure('Name', 'Distance and inputs', 'Color', 'w');
subplot(2,1,1); hold on; grid on;
for v = 1:numel(res), plot(t, res(v).dist); end
yline(P0.r, 'k--', 'r'); yline(0.85*P0.r, 'k:', '0.85r');
ylabel('||s - s_c|| [px]'); legend(res.name, 'Location', 'northwest');
subplot(2,1,2); plot(t(1:end-1), res(end).U.'); grid on;
ylabel('qd [rad/s]'); xlabel('t [s]'); title("Joint speeds: " + res(end).name);

%% robot-arm animation (same viewer as run_plant_demo / run_simulations)
% Drawn with the TRUE robot, since that is the arm that produced these images.
Pv = struct('ur5', robot_true, 'fx', P0.fx, 'fy', P0.fy, 'u0', P0.u0, 'v0', P0.v0, ...
            'depth', P0.depth, 'img_w', P0.img_w, 'img_h', P0.img_h, ...
            's_c', P0.s_c, 'r', P0.r, 'dt', P0.dt);
if strlength(video_dir) > 0 && ~isfolder(video_dir), mkdir(video_dir); end
for v = find(ismember([res.name], string(animate)))
    fprintf('Animating "%s" ...\n', res(v).name);
    args = {'Params', Pv, 'Step', anim_step, 'Speed', anim_speed};
    if strlength(video_dir) > 0
        args = [args, {'Video', fullfile(video_dir, "mpc_" + res(v).name + ".mp4")}]; %#ok<AGROW>
    end
    visualize_plant(t(:), res(v).Q.', res(v).S.', args{:});
    set(gcf, 'Name', "Closed loop: " + res(v).name);
end
