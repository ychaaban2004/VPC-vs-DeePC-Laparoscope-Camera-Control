function results = run_simulations(movements, opts)
%RUN_SIMULATIONS  Run the plant (System_Model) once per scissor movement, show it, and return the results.
%
%   results = run_simulations(movements)
%   results = run_simulations(movements, Visualize=false, PlotSignals=false)   % no figures (batch tests)
%   results = run_simulations(movements, Video="videos")                      % also save one .mp4 per movement
%
%   This is the one entry point for simulations. A test script builds a list of movements and passes it in;
%   this function feeds each one into the model, collects the outputs, and (optionally) animates them.
%
%   ---------- input: movements (struct array, one element per test) ----------
%     name      : text label, e.g. "L0-L1-L2-L3-L1"                         (optional)
%     d         : N x 2 scissor push per step [px per step]  -> model input 2 "Surgeon Movement (d_res)"
%       OR
%     waypoints : K x 2 pixel waypoints, first row = start (s0)            -> converted by make_movement
%     speed     : tip speed along the waypoints [px/s]                      (needed with waypoints)
%     hold      : time to wait at each waypoint [s]                         (optional, default 0)
%     qd        : N x 6 joint speeds [rad/s]                 -> model input 1 "JOINT SPEEDS"
%                 (optional, default zeros = camera still; later this comes from the controller)
%     T_end     : simulation length [s]                                     (optional; default = length of d / qd)
%   Inputs shorter than the run are padded with zeros (scissors stop, joints stop).
%
%   ---------- options ----------
%     Visualize   (true)  animate robot + camera image with visualize_plant
%     PlotSignals (true)  time plots of inputs and outputs
%     Step        (2)     animate every Step-th sample
%     Visible     (true)  false = draw figures without showing them
%     Video       ("")    folder for .mp4 files, one per movement; "" = no video
%     Model       ("System_Model")
%
%   ---------- output: results (struct array, one element per movement) ----------
%     name, t (N+1 x 1), q (N+1 x 6), s (N+1 x 2), d (N x 2), qd (N x 6)
%     s_still        tip pixel if the camera had never moved: s0 + running sum of d
%     frac_in_image  fraction of samples with the tip inside the 1920 x 1080 image
%     frac_in_fov    fraction of samples inside the FoV circle (Eq. 8)       [NaN if s_c or r empty]
%     avss           average violation severity, Eq. 22                     [NaN if s_c or r empty]
%
%   Example (from a test script):
%     system_params;
%     mv(1).name = "path";  mv(1).waypoints = [960 540; 1650 150; 300 950]; mv(1).speed = 300;
%     mv(2).name = "drift"; mv(2).d = repmat([5 0], 90, 1);
%     results = run_simulations(mv, Visualize=false);
%     disp([results.frac_in_fov])
%
%   Our choice, NOT in the paper: the scissor motion enters through Eq. 6's B_d*d term, written in pixels
%   as a still camera would see it (Eq. 6 has no separate instrument term).

arguments
    movements struct
    opts.Visualize (1,1) logical = true
    opts.PlotSignals (1,1) logical = true
    opts.Step (1,1) double {mustBePositive, mustBeInteger} = 2
    opts.Visible (1,1) logical = true
    opts.Video (1,1) string = ""
    opts.Model (1,1) string = "System_Model"
end

P = load_params();
hasFov = ~isempty(P.s_c) && ~isempty(P.r);
if strlength(opts.Video) > 0 && ~isfolder(opts.Video), mkdir(opts.Video); end

results = struct('name', {}, 't', {}, 'q', {}, 's', {}, 'd', {}, 'qd', {}, 's_still', {}, ...
                 'frac_in_image', {}, 'frac_in_fov', {}, 'avss', {});

for i = 1:numel(movements)
    mv = movements(i);
    name = string(field_or(mv, 'name', sprintf("movement %d", i)));

    % ---- scissor push d (N x 2) ----
    d = field_or(mv, 'd', []);
    if isempty(d) && ~isempty(field_or(mv, 'waypoints', []))
        sp = field_or(mv, 'speed', []);
        assert(~isempty(sp), 'Movement "%s": waypoints need a speed [px/s].', name);
        d = make_movement(mv.waypoints, sp, P.dt, Hold = field_or(mv, 'hold', 0));
    end
    if isempty(d), d = zeros(0, 2); end
    assert(size(d,2) == 2, 'Movement "%s": d must be N x 2.', name);

    % ---- joint speeds qd (N x 6) ----
    qd = field_or(mv, 'qd', []);
    if isempty(qd), qd = zeros(0, 6); end
    assert(size(qd,2) == 6, 'Movement "%s": qd must be N x 6.', name);

    % ---- run length ----
    T_end = field_or(mv, 'T_end', []);
    if isempty(T_end), N = max(size(d,1), size(qd,1)); else, N = round(T_end / P.dt); end
    assert(N >= 1, 'Movement "%s": nothing to simulate (give d, waypoints, qd or T_end).', name);
    d  = fit_rows(d, N);   qd = fit_rows(qd, N);

    % ---- simulate: external inputs in port order [time, input 1 (qd), input 2 (d)] ----
    t_in = (0:N)' * P.dt;
    in = Simulink.SimulationInput(opts.Model);
    in = in.setExternalInput([t_in, [qd; zeros(1,6)], [d; zeros(1,2)]]);
    in = in.setModelParameter('StopTime', sprintf('%.15g', N*P.dt), 'SaveOutput', 'on', ...
                              'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
    out = sim(in);

    q_sig = out.yout{1}.Values;                  % output 1: joint angles q(k)
    s_sig = out.yout{2}.Values;                  % output 2: tip pixel s(k)
    t = q_sig.Time;
    q = reshape(q_sig.Data, [], 6);
    s = squeeze(s_sig.Data);
    if size(s,1) == 2 && size(s,2) ~= 2, s = s.'; end

    % ---- summary numbers ----
    r_i.name = name; r_i.t = t; r_i.q = q; r_i.s = s; r_i.d = d; r_i.qd = qd;
    r_i.s_still = P.s0(:)' + [0 0; cumsum(d, 1)];
    inImage = s(:,1) >= 0 & s(:,1) <= P.img_w & s(:,2) >= 0 & s(:,2) <= P.img_h;
    r_i.frac_in_image = mean(inImage);
    if hasFov
        dist = vecnorm(s - P.s_c(:)', 2, 2);
        r_i.frac_in_fov = mean(dist <= P.r);
        r_i.avss = mean(max(0, dist/P.r - 1));          % Eq. 22
    else
        r_i.frac_in_fov = NaN; r_i.avss = NaN;
    end
    results(i) = r_i;
    fprintf('[%d/%d] %-30s  %5.1f s   in image %5.1f%%   in FoV circle %5.1f%%\n', i, numel(movements), ...
            name, t(end), 100*r_i.frac_in_image, 100*r_i.frac_in_fov);

    % ---- figures ----
    if opts.PlotSignals, plot_signals(r_i, P, opts.Visible); end
    if opts.Visualize
        args = {'Step', opts.Step, 'Visible', opts.Visible};
        if strlength(opts.Video) > 0
            args = [args, {'Video', fullfile(opts.Video, matlab.lang.makeValidName(name) + ".mp4")}];
        end
        visualize_plant(t, q, s, args{:});
    end
end
end

%% ---------- helpers ----------
function v = field_or(st, f, default)
if isfield(st, f) && ~isempty(st.(f)), v = st.(f); else, v = default; end
end

function x = fit_rows(x, N)
% pad with zero rows (stopped) or cut to exactly N rows
if size(x,1) < N, x = [x; zeros(N - size(x,1), size(x,2))]; else, x = x(1:N,:); end
end

function plot_signals(r, P, visible)
figure('Name', "Signals: " + r.name, 'Color', 'w', 'Visible', matlab.lang.OnOffSwitchState(visible));
tk = r.t(1:end-1);
subplot(4,1,1); plot(tk, r.qd); grid on; ylabel('q̇ [rad/s]'); title('Input 1: joint speeds');
subplot(4,1,2); plot(tk, r.d); grid on; ylabel('d [px/step]'); title('Input 2: scissor push'); legend('u', 'v');
subplot(4,1,3); plot(r.t, r.q); grid on; ylabel('q [rad]'); title('Output: joint angles q(k)');
subplot(4,1,4); plot(r.t, r.s(:,1), r.t, r.s(:,2)); grid on; hold on;
yline([0 P.img_h], ':', {'v = 0', 'v = img\_h'}); yline(P.img_w, ':', 'u = img\_w');
ylabel('pixel'); xlabel('t [s]'); legend('u', 'v', 'Location', 'northwest'); title('Output: tip pixel s(k)');
sgtitle(r.name, 'Interpreter', 'none');
end

function P = load_params()
system_params;   % runs in this function's workspace
names = {'dt','s0','img_w','img_h','s_c','r'};
for i = 1:numel(names)
    if exist(names{i}, 'var'), P.(names{i}) = eval(names{i}); else, P.(names{i}) = []; end
end
end
