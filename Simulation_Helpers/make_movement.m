function [d, p] = make_movement(waypoints, speed, dt, opts)
%MAKE_MOVEMENT  Turn a scissor path (pixel waypoints) into the per-step push d(k) for the plant.
%
%   d      = make_movement(waypoints, speed, dt)
%   [d, p] = make_movement(waypoints, speed, dt, Hold=1)
%
%   waypoints : K x 2  pixel points [u v] the scissor tip visits, in order.
%               The first row should be where the tip starts (s0 in system_params.m).
%   speed     : scalar  tip speed along the path [px/s]
%   dt        : scalar  sampling period [s]
%   Hold      : (option) time to stay still at each waypoint after arriving [s], default 0
%
%   d : N x 2  push per step [px per step]. Feeds the plant's "Surgeon Movement (d_res)" input,
%              i.e. the B_d * d term of Eq. 6.
%   p : (N+1) x 2  tip pixel along the path if the camera never moved (p(1,:) = waypoints(1,:)).
%
%   Our choice, NOT in the paper: the scissor path is written in pixels as a still camera would see it.
%   The paper (Sec. IV-A) only says the scissors were moved along L1 -> L2 -> L3 -> L1.
%
%   Example:
%     L0 = [960 540]; L1 = [1650 150]; L2 = [300 950]; L3 = [250 150];
%     d = make_movement([L0; L1; L2; L3; L1], 300, 1/30, Hold=1);

arguments
    waypoints (:,2) double
    speed (1,1) double {mustBePositive}
    dt (1,1) double {mustBePositive}
    opts.Hold (1,1) double {mustBeNonnegative} = 0
end

nHold = round(opts.Hold / dt);
d = zeros(0, 2);
for i = 1:size(waypoints,1) - 1
    seg = waypoints(i+1,:) - waypoints(i,:);
    n = max(1, ceil(norm(seg) / (speed*dt)));     % steps needed at this speed
    d = [d; repmat(seg/n, n, 1); zeros(nHold, 2)]; %#ok<AGROW>
end
p = waypoints(1,:) + [0 0; cumsum(d, 1)];
end
