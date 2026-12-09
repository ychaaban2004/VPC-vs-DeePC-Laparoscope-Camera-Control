%% deepc_build.m — build the DeePC controller step by step
% Run find_n.m first. Result: the struct D, used by deepc_step.m at every time step.
%
% Problem solved at every step (professor's whiteboard):
%   min over u, y, g   sum_{t=1}^{T_fut} ( y_t'*M'*Q*M*y_t + u_t'*R*u_t ) + lambda_2*||(I - Pi)*g||^2
%   subject to         [u_past; u_fut; y_past; y_fut] = H*g
%                      qdot_min <= u_t <= qdot_max,   q_min <= angles in y_t <= q_max   (same as the MPC)
% y is measured from the target [s_d; q0], so "M*y = 0" means "tip at the image centre".
clear; close all;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(here, root, fullfile(root, 'System'), fullfile(root, 'Simulation_Helpers'));
system_params; controller_params;

%% Step 1. Record data: Gaussian joint speeds into the Simulink model, scissors still
assert(T_data >= T_min, 'Not enough data: T_data must be at least %d', T_min);
rng(seed);
u_data = sigma_u * randn(m, T_data);                  % u_0 ... u_{T-1}
y_data = simulate_plant(u_data, zeros(2, T_data));    % y_0 ... y_T
y_data = y_data(:, 2:end) - [s_d; q0];                % u_t first shows up in y_{t+1}

%% Step 2. Hankel matrices: every column is one recorded window of L steps
H_u = hankel_matrix(u_data, L);                       % m*L x (T-L+1)
H_y = hankel_matrix(y_data, L);                       % p*L x (T-L+1)

%% Step 3. Split into past and future
U_past = H_u(1:m*T_past, :);      U_fut = H_u(m*T_past+1:end, :);
Y_past = H_y(1:p*T_past, :);      Y_fut = H_y(p*T_past+1:end, :);

%% Step 4. Projection Pi = pinv(Z)*Z, with Z = everything except the future outputs
Z      = [U_past; U_fut; Y_past];
Z_pinv = pinv(Z);
Pi     = Z_pinv * Z;
I_Pi   = eye(size(Z,2)) - Pi;                         % picks out the part of g that we fine

%% Step 5. Split g into an honest part and a fined part
% Every g that satisfies the constraints is
%       g = Z_pinv*[u_past; u_fut; y_past]  +  V*a
%           honest part                        fined part, (I - Pi)*g = V*a
% V holds the directions inside (I - Pi) that can change the tip prediction. All other directions
% only add to the fine, so the best g never uses them. This is the same problem as above, but with
% m*T_fut + 2*T_fut unknowns instead of one per column, so it solves fast.
M_all = kron(eye(T_fut), M);                          % M for all future steps
[V, ~, ~] = svd(I_Pi * (M_all*Y_fut)', 'econ');
V = I_Pi * V;

%% Step 6. Prediction: y_fut = Y_fut*g = F_past*[u_past; y_past] + F_u*u_fut + F_a*a
F      = Y_fut * Z_pinv;
i_up   = 1:m*T_past;                                  % columns of F that multiply u_past
i_uf   = m*T_past + (1:m*T_fut);                      % ... u_fut
i_yp   = m*L + (1:p*T_past);                          % ... y_past
F_past = F(:, [i_up i_yp]);
F_u    = F(:, i_uf);
F_a    = Y_fut * V;

%% Step 7. Cost as a QP in x = [u_fut; b], with b = sqrt(lambda_2)*a  (keeps the numbers well scaled)
F_x   = [F_u, F_a/sqrt(lambda_2)];                    % y_fut = F_past*[u_past; y_past] + F_x*x
Q_all = kron(eye(T_fut), M'*Q*M);                     % y_t'*M'*Q*M*y_t
R_all = kron(eye(T_fut), R);                          % u_t'*R*u_t
n_b   = size(V, 2);
H_qp  = 2*(F_x'*Q_all*F_x + blkdiag(R_all, eye(n_b)));   % b'*b = lambda_2*||(I - Pi)*g||^2
H_qp  = (H_qp + H_qp')/2;
G_qp  = 2*F_x'*Q_all*F_past;                          % linear term f = G_qp*[u_past; y_past]

%% Step 8. Limits
A_ang = kron(eye(T_fut), [zeros(6,2) eye(6)]);        % picks the joint angles out of y_fut
D.A      = [A_ang*F_x; -A_ang*F_x];
D.A_past = [A_ang*F_past; -A_ang*F_past];
D.b      = [repmat(q_max - q0, T_fut, 1); repmat(q0 - q_min, T_fut, 1)];
D.lb     = [repmat(qdot_min, T_fut, 1); -inf(n_b, 1)];
D.ub     = [repmat(qdot_max, T_fut, 1);  inf(n_b, 1)];

%% Step 9. Pack everything deepc_step.m needs
D.H = H_qp;  D.G = G_qp;  D.F_past = F_past;  D.F_x = F_x;
D.m = m;  D.p = p;  D.T_past = T_past;  D.T_fut = T_fut;  D.y_ref = [s_d; q0];
D.opts = optimoptions('quadprog', 'Display', 'off');
fprintf('DeePC built: n = %d, L = %d, T_past = %d, T_fut = %d, %d columns\n', n, L, T_past, T_fut, size(Z,2));

%% Step 10. Check: plan once, send the plan to the Simulink model, compare
% The scissors jump 100 px right and 50 px up, then stay still. DeePC plans how to centre them again.
d_test      = zeros(2, T_past + T_fut);
d_test(:,1) = [100; -50];
u_test      = zeros(m, T_past + T_fut);
y_test      = simulate_plant(u_test, d_test);
u_past      = u_test(:, 2:T_past+1);                  % arm still
y_past      = repmat(y_test(:, T_past+1), 1, T_past); % tip has been resting at the new spot
[~, u_plan, y_plan] = deepc_step(u_past, y_past, D);

u_test(:, T_past+1:end) = u_plan;
y_true = simulate_plant(u_test, d_test);
y_true = y_true(:, T_past+2:end);
fprintf('Tip distance from centre: start %.0f px, end of plan: predicted %.1f px, real %.1f px\n', ...
        norm(y_past(1:2,end) - s_d), norm(y_plan(1:2,end) - s_d), norm(y_true(1:2,end) - s_d));
fprintf('Biggest gap between predicted and real tip: %.1f px\n', max(vecnorm(y_plan(1:2,:) - y_true(1:2,:))));
