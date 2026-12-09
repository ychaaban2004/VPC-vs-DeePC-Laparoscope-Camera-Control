%% RUN_MPC_DEMO  Closed loop: MPC controller inside the group's Simulink model (System_Model.slx).
% Compares: no control, "tracking", "visibility" (and optionally "tracking_fov").
% Needs the closed-loop edits to System_Model.slx and system_params.m described in
% README_controller.md (Controller block, speed Sum, noise blocks).
% Uncertainty: the plant uses ur5_plant (every link 10% longer) and depth_plant from
% system_params, while the controller uses the nominal ur5 and depth. Plus process noise w
% and optional camera measurement noise.
% Ends by animating the robot arm and camera image with the repo's visualize_plant.
% Run from anywhere: it adds the repo folders to the path itself.
%
% NOTE: the model's InitFcn runs system_params in the base workspace before every simulation,
% which resets any base variable with the same name (sigma_w, sigma_meas, noise_seed, T, r, ...).
% So this script keeps its settings under different names and passes them with setVariable.
%
% Variant "deepc" runs DeePC through the same Controller block (use_controller = 2), so both
% controllers see the same plant, timing and noise. Its trained controller D is kept between runs
% (clearvars below spares it); delete it with "clear D" or use get_deepc_controller(Rebuild=true)
% to retrain after a plant change.
clearvars -except D; close all; clc;

here = fileparts(mfilename('fullpath'));           % .../mpc_controller
root = fileparts(here);
addpath(here, root);
for f = ["System", "Simulation_Helpers", "DeePC_Controller"]   % folders after the repo reorganization
    if isfolder(fullfile(root, f)), addpath(fullfile(root, f)); end
end

variants    = ["none", "tracking", "deepc"];   % also "tracking_fov" (MPC) and "deepc" (DeePC)
seed        = 1;
w_std       = 2;    % process noise std in Eq. 6 [px/step] (paper's number; negligible in px); try 0.5
v_std       = 5;        % camera measurement noise std on s [px]; try 2
random_pert = [];       % [] = use system_params' ur5_plant; e.g. 0.10 = random +-10% per link instead

animate    = [];   % which runs to animate; [] = skip the animation
anim_step  = 3;         % draw every 3rd sample (smaller = smoother, slower)
anim_speed = 2;         % playback speed: 1 = real time, 2 = twice as fast
video_dir  = "";        % e.g. "videos" to also save one .mp4 per animated run

mdl = 'System_Model';
P0  = mpc_params("tracking");
system_params;                                     % plant values: ur5_plant, depth_plant, ...
plant_robot = ur5_plant;
if ~isempty(random_pert)
    rng(seed);
    plant_robot = perturb_robot(ur5, random_pert);
end

%% surgeon path (same as run_simulation.m)
L0 = [960 540]; L1 = [1650 150]; L2 = [300 950]; L3 = [250 150];
d = make_movement([L0; L1; L2; L3; L1], 300, P0.dt, Hold = 1);
d = [d; zeros(round(1/P0.dt), 2)];                 % 1 s with the scissors still at the end
N = size(d, 1);
t_in = (0:N)'*P0.dt;

if any(variants == "deepc")
    get_deepc_controller();                        % trains DeePC once (or reuses D), checks the model
    if ~isempty(random_pert)
        warning('DeePC was trained on system_params'' ur5_plant, not on the random_pert robot.');
    end
end

res = struct([]);
for v = 1:numel(variants)
    name = variants(v);
    ctrl_id = 1;                                   % 0 = none, 1 = MPC, 2 = DeePC (read by the Controller block)
    if name == "none", ctrl_id = 0; elseif name == "deepc", ctrl_id = 2; end
    assignin('base', 'mpc_variant', name);         % read by mpc_block (ignored for none/deepc)
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('use_controller', ctrl_id);
    in = in.setVariable('ur5_plant',  plant_robot);% plant robot; the controller keeps the nominal ur5
    in = in.setVariable('sigma_w',    w_std);      % process noise (Random Number block on d_res)
    in = in.setVariable('sigma_meas', v_std);      % measurement noise (Random Number block on s)
    in = in.setVariable('noise_seed', seed);       % same noise sequences for every variant
    in = in.setExternalInput([t_in, zeros(N+1, 6), [d; zeros(1,2)]]);   % JOINT SPEEDS inport unused in closed loop
    in = in.setModelParameter('StopTime', sprintf('%.15g', N*P0.dt), 'SaveOutput', 'on', ...
                              'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
    out = sim(in);
    lg  = mpc_block();                             % controller log of this run

    t  = out.yout{1}.Values.Time.';
    Qh = sig2mat(out.yout{1}.Values, 6);           % q(k),  6 x (N+1)
    S  = sig2mat(out.yout{2}.Values, 2);           % true s(k), 2 x (N+1)
    U  = sig2mat(out.yout{3}.Values, 6);           % applied qd(k)
    U  = U(:, 1:N);

    if isempty(lg) || isempty(lg.solve_time)       % "none" / "deepc": mpc_block never ran
        lg = struct('exitflag', 1, 'solve_time', 0, 'dhat', zeros(2,0));
        if name == "deepc", lg.solve_time = NaN; end   % DeePC solve time isn't logged
    end
    dist = vecnorm(S - P0.s_c, 2, 1);
    res(v).name   = name;  res(v).S = S;  res(v).Q = Qh;  res(v).U = U;  res(v).dist = dist;  res(v).log = lg;
    res(v).fovsr  = 100*mean(dist <= P0.r);                      % FoV success rate
    res(v).avss   = mean(max(0, dist/P0.r - 1));                 % Eq. 22
    res(v).motion = sum(U.^2, 'all')*P0.dt;                      % MAC proxy (Eq. 24 with M = I)
    fprintf('%-12s FoVSR %6.2f %%  AVSS %.4f  max|s-s_c| %4.0f px  motion %.4f  solve %4.1f ms (max %4.1f)  QP fails %d\n', ...
            name, res(v).fovsr, res(v).avss, max(dist), res(v).motion, ...
            1e3*mean(lg.solve_time), 1e3*max(lg.solve_time), sum(lg.exitflag <= 0));   % DeePC: solve time shows NaN (not logged)
end

% one fixed colour per controller, used in every figure
colors = struct('none',         [0.55 0.55 0.55], ...   % grey
    'tracking',     [0.00 0.45 0.74], ...   % blue
    'tracking_fov', [0.47 0.67 0.19], ...   % green
    'visibility',   [0.49 0.18 0.56], ...   % purple
    'deepc',        [0.85 0.33 0.10]);      % orange
col = @(name) colors.(char(name));

%% plots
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
h = gobjects(numel(res), 1);
for v = 1:numel(res) 
    if res(v).name == "none", continue; end
    h(v) = plot(t, res(v).dist, 'Color', col(res(v).name)); 
end
xlim([0 t(end)]);
yline(P0.r, 'k--', 'r'); yline(0.85*P0.r, 'k:', '0.85r');
ylabel('||s - s_c|| [px]', 'FontSize', 14); xlabel('t [s]', 'FontSize', 14); 
legend('mpc', 'deepc', 'Location', 'northwest', 'FontSize', 14); title("Distance from center", 'FontSize', 18);
subplot(2,1,2); hold on; grid on;
for v = 1:numel(res)
    if res(v).name == "none", continue; end        % no control: speeds are all zero
    qd_avg = mean(abs(res(v).U), 1);                % average |qd| over the six joints, at each step
    plot(t(1:end-1), qd_avg, 'Color', col(res(v).name), 'DisplayName', res(v).name);
end
xlim([0 t(end)]);
ylabel('mean |qd_j| over joints [rad/s]', 'FontSize', 14); xlabel('t [s]', 'FontSize', 14);
title('Average joint speed', 'FontSize', 18); legend('mpc', 'deepc', 'Location', 'northwest', 'FontSize', 14);

%% robot-arm animation (same viewer as run_simulation)
% Drawn with the PLANT's robot and depth, since that is the arm that produced these images.
Pv = struct('ur5', plant_robot, 'fx', P0.fx, 'fy', P0.fy, 'u0', P0.u0, 'v0', P0.v0, ...
            'depth', depth_plant, 'img_w', P0.img_w, 'img_h', P0.img_h, ...   % plant geometry, not the controller's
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

function X = sig2mat(sig, n)
%SIG2MAT  Logged signal -> n x K matrix, whether Simulink stored it as K x n or n x 1 x K.
X = squeeze(sig.Data);
if size(X, 1) ~= n, X = X.'; end
end
