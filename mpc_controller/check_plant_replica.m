%% CHECK_PLANT_REPLICA  Does plant_step.m reproduce System_Model.slx? Run once from the repo root.
% Feeds the same open-loop joint speeds and scissor push to both and compares s(k).
% Also tells you the timing of the Simulink s output, which decides where the Unit Delay goes.
clear; close all;
P = mpc_params("tracking");

rng(0);
N  = 90;
qd = 0.02*sin((1:N)'*P.dt*[1 2 3 1.5 2.5 0.5]);   % small, smooth joint speeds
d  = repmat([3 -2], N, 1);                          % constant scissor push [px/step]

mv = struct('name', "replica check", 'd', d, 'qd', qd);
r  = run_simulations(mv, Visualize = false, PlotSignals = false);
s_sim = r.s.';                                      % 2 x (samples)

% MATLAB copy, nominal robot (System_Model uses the nominal ur5 from system_params)
s = P.s0;  q = P.q0;  S = s;
for k = 1:N
    [s, q] = plant_step(s, q, qd(k,:), d(k,:), [0; 0], P.robot, P);
    S(:, end+1) = s; %#ok<AGROW>
end

n = min(size(s_sim, 2), size(S, 2)) - 1;
e_aligned = max(abs(s_sim(:, 1:n)   - S(:, 1:n)),   [], 'all');   % sim(k) = s(k)
e_ahead   = max(abs(s_sim(:, 1:n)   - S(:, 2:n+1)), [], 'all');   % sim(k) = s(k+1)
fprintf('max |s_sim - s_copy|  aligned: %.3g px   sim one step ahead: %.3g px\n', e_aligned, e_ahead);
if e_ahead < 1e-6
    disp('Simulink s output is the UPDATED s (direct feedthrough from qd). In closed loop,');
    disp('put a Unit Delay between the controller output and the JOINT SPEEDS input.');
elseif e_aligned < 1e-6
    disp('Simulink s output is s(k) (no feedthrough). The controller can feed JOINT SPEEDS directly.');
else
    disp('No match: compare system_params values, the robot used by the Get Jacobian blocks, and w_k.');
end
