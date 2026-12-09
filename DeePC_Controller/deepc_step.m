function [u, u_plan, y_plan] = deepc_step(u_past, y_past, D)
%DEEPC_STEP  One online step of DeePC. D comes from deepc_build.m.
%   u_past : m x T_past  last joint speeds sent,      oldest first
%   y_past : p x T_past  last outputs [s; q] measured, oldest first (newest = now)
%   u      : m x 1       joint speeds to send now (first move of the plan)
%   u_plan, y_plan       the whole plan over T_fut steps
past = [u_past(:); reshape(y_past - D.y_ref, [], 1)];            % what just happened
[x, ~, flag] = quadprog(D.H, D.G*past, D.A, D.b - D.A_past*past, [], [], D.lb, D.ub, [], D.opts);
if flag <= 0 || isempty(x), error('deepc_step:noSolution', 'quadprog failed (exit flag %d)', flag); end
u_plan = reshape(x(1:D.m*D.T_fut), D.m, D.T_fut);
y_plan = reshape(D.F_past*past + D.F_x*x, D.p, D.T_fut) + D.y_ref;
u      = u_plan(:, 1);                                           % send only the first move
end
