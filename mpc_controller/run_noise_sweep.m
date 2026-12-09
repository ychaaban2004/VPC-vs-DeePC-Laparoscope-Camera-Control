%% RUN_NOISE_SWEEP  MPC in System_Model.slx under increasing noise (no animation).
% Same closed loop and surgeon path as run_mpc_demo. Varies one noise source at a time:
%   camera measurement noise v on the s the controller sees   (sigma_meas, px)
%   process noise w added to d_res in Eq. 6                    (sigma_w,   px/step)
% Each condition is repeated over several seeds; the table shows the means.
% The plant keeps the model error from system_params (ur5_plant, depth_plant).
% Output: table in the Command Window, noise_sweep_results.csv, and one figure.
% Add "deepc" to variants to run DeePC through the same Controller block (use_controller = 2).
clearvars -except D; close all; clc;

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(here, root);
for f = ["System", "Simulation_Helpers", "DeePC_Controller"]
    if isfolder(fullfile(root, f)), addpath(fullfile(root, f)); end
end

%% settings (names differ from system_params' on purpose: its InitFcn run would reset them)
variants  = ["tracking", "deepc"];
v_levels  = [0 1 2 5];          % [px]      measurement noise std, with w = 0
w_levels  = [0.5 1 2];          % [px/step] process noise std, with v = 0
seeds     = 1:3;                % repeats per condition (more = smoother averages, slower)

%% conditions: [v_std, w_std], one source at a time (the noise-free case appears once)
conds = [v_levels(:), zeros(numel(v_levels), 1);      % measurement noise only
         zeros(numel(w_levels), 1), w_levels(:);      % process noise only
         2 1;                                         % both: moderate
         5 2];

%% surgeon path (same as run_mpc_demo)
P0 = mpc_params("tracking");
L0 = [960 540]; L1 = [1650 150]; L2 = [300 950]; L3 = [250 150];
d  = make_movement([L0; L1; L2; L3; L1], 300, P0.dt, Hold = 1);
d  = [d; zeros(round(1/P0.dt), 2)];
N  = size(d, 1);
t_in = (0:N)'*P0.dt;

if any(variants == "deepc"), get_deepc_controller(); end   % train once (or reuse D), check the model

nruns = size(conds, 1)*numel(variants)*numel(seeds);
fprintf('%d simulations to run...\n', nruns);
rows = {};
run_no = 0;
for c = 1:size(conds, 1)
    v_std = conds(c, 1);  w_std = conds(c, 2);
    for iv = 1:numel(variants)
        name = variants(iv);
        m = zeros(numel(seeds), 8);
        for k = 1:numel(seeds)
            run_no = run_no + 1;
            assignin('base', 'mpc_variant', name);
            in = Simulink.SimulationInput('System_Model');
            in = in.setVariable('use_controller', 1 + (name == "deepc"));   % 1 = MPC, 2 = DeePC
            in = in.setVariable('sigma_w',    w_std);
            in = in.setVariable('sigma_meas', v_std);
            in = in.setVariable('noise_seed', seeds(k));
            in = in.setExternalInput([t_in, zeros(N+1, 6), [d; zeros(1,2)]]);
            in = in.setModelParameter('StopTime', sprintf('%.15g', N*P0.dt), 'SaveOutput', 'on', ...
                                      'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
            out = sim(in);
            lg  = mpc_block();
            if isempty(lg) || isempty(lg.solve_time)         % DeePC run: mpc_block never ran
                lg = struct('exitflag', NaN, 'solve_time', NaN);
            end
            qp_fails = sum(lg.exitflag <= 0);
            if all(isnan(lg.exitflag)), qp_fails = NaN; end  % not logged for DeePC

            S = sig2mat(out.yout{2}.Values, 2);              % TRUE s (metrics never use the noisy one)
            U = sig2mat(out.yout{3}.Values, 6);  U = U(:, 1:N);
            dist = vecnorm(S - P0.s_c, 2, 1);
            err  = vecnorm(S - P0.s_d, 2, 1);
            m(k, :) = [100*mean(dist <= P0.r), ...           % FoV success rate [%]
                       mean(max(0, dist/P0.r - 1)), ...      % AVSS (Eq. 22)
                       mean(err), max(dist), ...             % mean tracking error, worst distance [px]
                       sum(U.^2, 'all')*P0.dt, ...           % motion (MAC proxy)
                       sum(diff(U, 1, 2).^2, 'all'), ...     % jitter: how much the command changes step to step
                       qp_fails, ...                         % QP failures
                       1e3*mean(lg.solve_time)];             % mean solve time [ms]
            fprintf('[%2d/%2d] %-10s v=%g w=%g seed=%d  FoVSR %.1f%%  mean err %.0f px  jitter %.3g\n', ...
                    run_no, nruns, name, v_std, w_std, seeds(k), m(k,1), m(k,3), m(k,6));
        end
        mu = mean(m, 1);
        rows(end+1, :) = {char(name), v_std, w_std, mu(1), mu(2), mu(3), mu(4), mu(5), mu(6), mu(7), mu(8)}; %#ok<SAGROW>
    end
end

results = cell2table(rows, 'VariableNames', {'variant', 'v_std_px', 'w_std_px', 'FoVSR_pct', 'AVSS', ...
                     'mean_err_px', 'max_dist_px', 'motion', 'jitter', 'QP_fails', 'solve_ms'});
disp(results);
writetable(results, fullfile(here, 'noise_sweep_results3.csv'));
fprintf('Saved %s\n', fullfile(here, 'noise_sweep_results3.csv'));

%% figure: each metric against each noise source
figure('Name', 'Noise sweep', 'Color', 'w');
metrics = {'FoVSR_pct', 'mean_err_px', 'jitter'};
labels  = {'FoV success rate [%]', 'mean |s - s_d| [px]', 'jitter \Sigma||\Delta qd||^2'};
for j = 1:numel(metrics)
    subplot(2, numel(metrics), j); hold on; grid on;
    for iv = 1:numel(variants)
        r = results(strcmp(results.variant, variants(iv)) & results.w_std_px == 0, :);
        plot(r.v_std_px, r.(metrics{j}), '-o', 'DisplayName', variants(iv));
    end
    xlabel('measurement noise v std [px]', 'FontSize', 12); ylabel(labels{j}, 'FontSize', 12); legend('mpc', 'deepc', 'Location', 'best', 'FontSize', 10);
    subplot(2, numel(metrics), numel(metrics) + j); hold on; grid on;
    for iv = 1:numel(variants)
        r = results(strcmp(results.variant, variants(iv)) & results.v_std_px == 0, :);
        plot(r.w_std_px, r.(metrics{j}), '-o', 'DisplayName', variants(iv));
    end
    xlabel('process noise w std [px/step]', 'FontSize', 12); ylabel(labels{j}, 'FontSize', 12); legend('mpc', 'deepc', 'Location', 'best', 'FontSize', 10);
end


%% figure 2: combined noise cases, one row per case
% For each controller: no noise, v alone, w alone, and v and w together.
combo = unique(results{results.v_std_px > 0 & results.w_std_px > 0, {'v_std_px', 'w_std_px'}}, 'rows');
if ~isempty(combo)
    figure('Name', 'Noise sweep: combined cases', 'Color', 'w', 'Position', [100 100 1300 650]);
    tl = tiledlayout(size(combo, 1), numel(metrics), 'TileSpacing', 'compact', 'Padding', 'compact');
    pick = @(iv, v, w) results(strcmp(results.variant, variants(iv)) & ...
        results.v_std_px == v & results.w_std_px == w, :);
    nv = numel(variants);
    for c = 1:size(combo, 1)
        vc = combo(c, 1);  wc = combo(c, 2);
        cases = [0 0; vc 0; 0 wc; vc wc];                 % no noise, v only, w only, both
        names = {'no noise', 'v only', 'w only', 'v and w together'};
        for j = 1:numel(metrics)
            Y = NaN(nv, size(cases, 1));                   % rows: controllers, columns: cases
            for iv = 1:nv
                for ic = 1:size(cases, 1)
                    r = pick(iv, cases(ic, 1), cases(ic, 2));
                    if ~isempty(r), Y(iv, ic) = r.(metrics{j}); end   % NaN if that case wasn't run
                end
            end
            nexttile;
            bar(1:nv + (nv == 1), [Y; NaN(nv == 1, size(Y, 2))]);    % NaN row keeps bars grouped with one controller
            xlim([0.5, nv + 0.5]); xticks(1:nv); xticklabels(replace(cellstr(variants), 'tracking', 'mpc')); grid on;
            xlabel('controller', 'FontSize', 12); ylabel(labels{j}, 'FontSize', 12);
            if j == 2, title(sprintf('v = %g px, w = %g px/step', vc, wc)); end   % one title per row
        end
    end
    lg = legend(names, 'FontSize', 11);
    lg.Layout.Tile = 'east';                           % one legend for the whole figure, outside the grid
end

function X = sig2mat(sig, n)
X = squeeze(sig.Data);
if size(X, 1) ~= n, X = X.'; end
end
