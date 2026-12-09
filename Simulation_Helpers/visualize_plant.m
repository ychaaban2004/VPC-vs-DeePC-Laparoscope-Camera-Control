function visualize_plant(t, q, s, opts)
%VISUALIZE_PLANT  Animate the robot arm (3D) next to the camera image (2D), like the paper's figures.
%
%   visualize_plant(t, q, s)                  animate a simulation result
%   visualize_plant(t, q, s, Step=3)          draw every 3rd sample (faster)
%   visualize_plant(t, q, s, Video="run.mp4") also save an .mp4
%
%   t : N x 1 time [s]
%   q : N x 6 joint angles [rad]        (plant output port 1)
%   s : N x 2 tip pixel [u v] [px]      (plant output port 2, Eq. 6)
%
%   Left : UR5 + laparoscope camera, the camera's field of view drawn as a pyramid out to the
%          working depth d, and the instrument tip placed where pixel s sits at depth d.
%   Right: the camera image (img_w x img_h), image centre (u0, v0), FoV circle of Eq. 8 if s_c and r
%          are set in system_params.m, the path of s(k), and the current tip pixel.
%
%   Display only: placing the tip / pyramid in 3D uses the pinhole back-projection
%       p_cam = d * [(u-u0)/fx; (v-v0)/fy; 1],  p_world = T(q) * p_cam
%   which is NOT written in the paper (Sec. II only says a 3D point "projects onto the image plane").
%   It is never used inside the plant.

arguments
    t (:,1) double
    q (:,6) double
    s (:,2) double
    opts.Params struct = struct()      % values from system_params.m; loaded automatically if empty
    opts.Step (1,1) double {mustBePositive, mustBeInteger} = 1
    opts.Speed (1,1) double {mustBePositive} = 1   % 1 = real time, 2 = twice as fast
    opts.Video (1,1) string = ""       % e.g. "demo.mp4"; "" = no video
    opts.Visible (1,1) logical = true
    opts.StartDelay (1,1) double {mustBeNonnegative} = 2   % [s] wait after the window opens, before playing
end

P = opts.Params;
if isempty(fieldnames(P)), P = load_params(); end
N = numel(t);
assert(size(q,1) == N && size(s,1) == N, 't, q and s must have the same number of rows');

%% ---------- figure layout ----------
fig = figure('Name', 'Laparoscope plant', 'Color', 'w', 'Position', [80 80 1400 600], ...
             'Visible', matlab.lang.OnOffSwitchState(opts.Visible));
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

%% ---------- left: 3D robot ----------
ax3 = nexttile(tl);
show(P.ur5, q(1,:)', 'Parent', ax3, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
hold(ax3, 'on'); grid(ax3, 'on'); axis(ax3, 'equal');
view(ax3, 135, 25);
xlabel(ax3, 'x [m]'); ylabel(ax3, 'y [m]'); zlabel(ax3, 'z [m]');
title(ax3, 'Robot arm and camera');
hFov  = plot3(ax3, nan, nan, nan, '-', 'Color', [0.2 0.5 1], 'LineWidth', 1);   % view pyramid
hAxis = plot3(ax3, nan, nan, nan, '--', 'Color', [0.2 0.5 1]);                  % optical axis to depth d
hTip  = plot3(ax3, nan, nan, nan, 'o', 'MarkerSize', 7, 'MarkerFaceColor', [0.85 0.2 0.2], 'MarkerEdgeColor', 'k');
hTip3 = plot3(ax3, nan, nan, nan, '-', 'Color', [0.85 0.2 0.2 0.5]);              % tip path in 3D
tipPath = nan(N, 3);

% image corners (for the pyramid)
corners = [0 0; P.img_w 0; P.img_w P.img_h; 0 P.img_h];

%% ---------- right: camera image ----------
ax2 = nexttile(tl);
hold(ax2, 'on'); box(ax2, 'on'); axis(ax2, 'equal');
mx = 0.25*P.img_w; my = 0.25*P.img_h;                       % margin so leaving the image is visible
axis(ax2, [-mx P.img_w+mx -my P.img_h+my]);
set(ax2, 'YDir', 'reverse');                                 % pixel v grows downward
rectangle(ax2, 'Position', [0 0 P.img_w P.img_h], 'EdgeColor', 'k', 'LineWidth', 1.5, 'FaceColor', [0.97 0.97 0.97]);
hC = plot(ax2, P.u0, P.v0, '+', 'Color', [0.4 0.4 0.4], 'MarkerSize', 12);      % image centre
hL = hC; legs = {'image centre (u_0, v_0)'};
hasFov = isfield(P, 's_c') && isfield(P, 'r') && ~isempty(P.s_c) && ~isempty(P.r);
if hasFov                                                    % Eq. 8: h(s) = r^2 - ||s - s_c||^2 >= 0
    th = linspace(0, 2*pi, 200);
    hL(end+1) = plot(ax2, P.s_c(1) + P.r*cos(th), P.s_c(2) + P.r*sin(th), '--', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.5);
    legs{end+1} = 'FoV circle (Eq. 8)';
end
hTrail = plot(ax2, nan, nan, '-', 'Color', [0.85 0.2 0.2 0.6], 'LineWidth', 1.2);
hNow   = plot(ax2, nan, nan, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.85 0.2 0.2], 'MarkerEdgeColor', 'k');
legend(ax2, [hL hTrail hNow], [legs, {'tip path s(k)', 'tip now'}], ...
       'Location', 'southoutside', 'Orientation', 'horizontal');
xlabel(ax2, 'u [px]'); ylabel(ax2, 'v [px]');
hTitle = title(ax2, '');
hStat  = text(ax2, -mx + 20, -my + 40, '', 'FontWeight', 'bold', 'FontSize', 11);

%% ---------- video ----------
vw = [];
if strlength(opts.Video) > 0
    vw = VideoWriter(opts.Video, 'MPEG-4');
    vw.FrameRate = max(1, round(opts.Speed / (opts.Step * median(diff(t)))));
    open(vw);
end

%% ---------- animation loop ----------
idx = [1:opts.Step:N, N]; idx = unique(idx);

%% ---------- freeze the 3-D view so it doesn't rescale every frame ----------
% Auto limits + axis equal make the 3-D axes zoom as the camera pyramid and tip path move.
% Compute limits covering every drawn frame once, then fix them.
pts = zeros(3, 6*numel(idx));
for j = 1:numel(idx)
    Tj = getTransform(P.ur5, q(idx(j),:)', 'camera');
    cj = zeros(3, 4);
    for i = 1:4, cj(:,i) = backproject(P, Tj, corners(i,:)); end
    pts(:, 6*j-5:6*j) = [Tj(1:3,4), cj, backproject(P, Tj, s(idx(j),:))];
end
drawnow;                                   % the robot at q(1) is now inside the auto limits
lo  = min([[ax3.XLim(1); ax3.YLim(1); ax3.ZLim(1)], min(pts, [], 2)], [], 2);
hi  = max([[ax3.XLim(2); ax3.YLim(2); ax3.ZLim(2)], max(pts, [], 2)], [], 2);
pad = 0.10*max(hi - lo);
set(ax3, 'XLim', [lo(1)-pad, hi(1)+pad], 'YLim', [lo(2)-pad, hi(2)+pad], 'ZLim', [lo(3)-pad, hi(3)+pad]);
axis(ax3, 'vis3d');  

if opts.Visible                         % show the window and give it time to appear before playing
    drawnow; pause(opts.StartDelay);
end
tStart = tic;
for k = idx
    qk = q(k,:)';
    T  = getTransform(P.ur5, qk, 'camera');

    % left: robot, view pyramid, tip
    show(P.ur5, qk, 'Parent', ax3, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
    c0 = T(1:3,4);
    cw = zeros(3,4);
    for i = 1:4, cw(:,i) = backproject(P, T, corners(i,:)); end
    L = [c0 cw(:,1) nan(3,1) c0 cw(:,2) nan(3,1) c0 cw(:,3) nan(3,1) c0 cw(:,4) nan(3,1) cw cw(:,1)];
    set(hFov, 'XData', L(1,:), 'YData', L(2,:), 'ZData', L(3,:));
    ca = backproject(P, T, [P.u0 P.v0]);
    set(hAxis, 'XData', [c0(1) ca(1)], 'YData', [c0(2) ca(2)], 'ZData', [c0(3) ca(3)]);
    pw = backproject(P, T, s(k,:));
    tipPath(k,:) = pw';
    set(hTip, 'XData', pw(1), 'YData', pw(2), 'ZData', pw(3));
    set(hTip3, 'XData', tipPath(:,1), 'YData', tipPath(:,2), 'ZData', tipPath(:,3));

    % right: image
    set(hTrail, 'XData', s(1:k,1), 'YData', s(1:k,2));
    set(hNow, 'XData', s(k,1), 'YData', s(k,2));
    set(hTitle, 'String', sprintf('Camera image   t = %.2f s   s = [%.0f, %.0f] px', t(k), s(k,1), s(k,2)));
    inImage = s(k,1) >= 0 && s(k,1) <= P.img_w && s(k,2) >= 0 && s(k,2) <= P.img_h;
    if hasFov
        inFov = norm(s(k,:)' - P.s_c(:)) <= P.r;
        if inFov, msg = 'inside FoV circle'; col = [0.2 0.6 0.2];
        elseif inImage, msg = 'outside FoV circle'; col = [0.9 0.5 0];
        else, msg = 'OUT OF IMAGE'; col = [0.85 0.1 0.1]; end
    else
        if inImage, msg = 'in image'; col = [0.2 0.6 0.2]; else, msg = 'OUT OF IMAGE'; col = [0.85 0.1 0.1]; end
    end
    set(hStat, 'String', msg, 'Color', col);

    drawnow limitrate;
    if ~isempty(vw), writeVideo(vw, getframe(fig)); end
    if opts.Visible                                         % pace to (Speed x) real time
        lag = (t(k) - t(1))/opts.Speed - toc(tStart);
        if lag > 0, pause(lag); end
    end
end
drawnow;
if ~isempty(vw), close(vw); fprintf('Video saved: %s\n', opts.Video); end
end

%% ---------- helpers ----------
function pw = backproject(P, T, uv)
% pixel (u, v) at depth d -> world point (display only, NOT in paper)
pc = P.depth * [(uv(1) - P.u0)/P.fx; (uv(2) - P.v0)/P.fy; 1];
pw = T(1:3,1:3)*pc + T(1:3,4);
end

function P = load_params()
system_params;   % runs in this function's workspace
names = {'ur5','fx','fy','u0','v0','depth','img_w','img_h','s_c','r','dt'};
for i = 1:numel(names)
    if exist(names{i}, 'var'), P.(names{i}) = eval(names{i}); end
end
end
