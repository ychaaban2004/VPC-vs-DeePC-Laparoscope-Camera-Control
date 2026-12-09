function u = deepc_block(s, q)
%DEEPC_BLOCK  Called by the DeePC block in DeePC_Model.slx at every time step.
%   s : 2x1 tip pixel, q : 6x1 joint angles (measured now)   ->   u : 6x1 joint speeds to send
%   Remembers the last T_past inputs and outputs. "clear deepc_block" resets it
%   (the model does this at every start). The controller D comes from deepc_build.m.
persistent D u_past y_past
y = [s(:); q(:)];
if isempty(D)
    D      = evalin('base', 'D');
    u_past = zeros(D.m, D.T_past);            % before the start: arm still
    y_past = repmat(y, 1, D.T_past);          % and tip resting where it is now
else
    y_past = [y_past(:, 2:end), y];           % drop the oldest, add the newest
end
u      = deepc_step(u_past, y_past, D);
u_past = [u_past(:, 2:end), u];
end
