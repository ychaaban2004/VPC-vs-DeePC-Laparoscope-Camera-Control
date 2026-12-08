function robot_true = perturb_robot(robot, frac, opts)
%PERTURB_ROBOT  "True" plant robot: every link offset scaled by an independent factor in
%   [1-frac, 1+frac]  (Wang Sec. IV-A: "a 10% perturbation was injected into DH parameters").
%
%   robot_true = perturb_robot(ur5, 0.10)
%   robot_true = perturb_robot(ur5, 0.10, Exclude=["camera"])   % default: keep the scope length
%
%   loadrobot's UR5 is built from URDF fixed transforms rather than DH tables, so the link
%   lengths are perturbed directly. Call rng(seed) first for repeatable runs.

arguments
    robot rigidBodyTree
    frac (1,1) double {mustBeNonnegative}
    opts.Exclude (1,:) string = "camera"     % laparoscope length = camera calibration, a separate test
end

robot_true = copy(robot);
names = string(robot_true.BodyNames);
for i = 1:numel(names)
    if any(names(i) == opts.Exclude), continue; end
    body = getBody(robot_true, char(names(i)));
    T = body.Joint.JointToParentTransform;
    if all(abs(T(1:3,4)) < 1e-12), continue; end          % pure rotations stay as they are
    T(1:3,4) = T(1:3,4) * (1 + frac*(2*rand - 1));       % one factor per link: length changes, direction does not
    jnt = copy(body.Joint);
    setFixedTransform(jnt, T);
    replaceJoint(robot_true, char(names(i)), jnt);
end
end
