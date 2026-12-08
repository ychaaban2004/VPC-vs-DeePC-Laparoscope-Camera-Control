function [qd, st, info] = mpc_step(s, q, st, P)
%MPC_STEP  One step of the visual predictive controller (Wang Eq. 7, solved as a QP).
%
%   [qd, st, info] = mpc_step(s, q, st, P)
%     s  : 2x1 measured tool-tip pixel s(k)
%     q  : 6x1 measured joint angles q(k)
%     st : controller memory; pass [] on the first call, then pass back what you get
%     P  : from mpc_params
%     qd : 6x1 joint speeds to apply (first move of the optimal plan)
%
%   Prediction model (Eq. 6 without the unknown terms, J_s frozen over the horizon):
%     s(k+i+1) = s(k+i) + dt*J_s(q_k, s_k)*qd(k+i) + dhat
%     q(k+i+1) = q(k+i) + dt*qd(k+i)
%   dhat (offset-free MPC) is last step's model mismatch: the surgeon's motion plus model error.
%   It is the same quantity as the GPR training target of Eq. 10, so a GPR can replace it later.

s = s(:);  q = q(:);
nu = 6;  Np = P.Np;  Nc = P.Nc;  dt = P.dt;  nU = nu*Nc;
if isempty(st)
    st = struct('s_prev', [], 'u_prev', zeros(nu,1), 'Js_prev', [], ...
                'dhat', zeros(2,1), 'U_plan', zeros(nu, Nc));
end

%% 1. nominal image Jacobian at the current measurement (Eq. 5)
Js = image_jacobian(s, q, P.robot, P);

%% 2. disturbance estimate: what moved s that the model did not explain
if ~isempty(st.s_prev)
    raw     = s - st.s_prev - dt*st.Js_prev*st.u_prev;
    st.dhat = (1 - P.lambda)*st.dhat + P.lambda*raw;
end

%% 3. condensed prediction: S = Sx + Su*U, Qpred = Qx + Mq*U   (U = [u_0; ...; u_{Nc-1}])
Su = kron(P.M, dt*Js);                                 % 2Np x 6Nc
Sx = repmat(s, Np, 1) + kron((1:Np)', st.dhat);        % free response incl. predicted drift
Sd = repmat(P.s_d, Np, 1);
Mq = kron(P.M, dt*eye(nu));                            % 6Np x 6Nc
Qx = repmat(q, Np, 1);

%% 4. cost (Eq. 7):  sum_i (s_i - s_d)'Q(s_i - s_d) + sum_j u_j' R u_j
Qb = kron(eye(Np), P.Q);
Rb = kron(eye(Nc), P.R);
H  = 2*(Su.'*Qb*Su + Rb);
f  = 2*Su.'*Qb*(Sx - Sd);

%% 5. constraints: joint limits (Eq. 7), speed limits as bounds
A  = [Mq; -Mq];
b  = [repmat(P.q_max, Np, 1) - Qx;  Qx - repmat(P.q_min, Np, 1)];
lb = -repmat(P.qd_max, Nc, 1);
ub =  repmat(P.qd_max, Nc, 1);

%% 6. FoV (Eq. 8) as a soft polygon constraint on every predicted s_i:  Nf*(s_i - s_c) <= b_poly + e_i
if P.use_fov
    nf = size(P.Nf, 1);
    H  = blkdiag(H, 2*P.rho*eye(Np));
    f  = [f; P.rho*ones(Np, 1)];
    A  = [A, zeros(size(A,1), Np)];
    Af = zeros(nf*Np, nU + Np);
    bf = zeros(nf*Np, 1);
    for i = 1:Np
        rows = (i-1)*nf + (1:nf);
        Af(rows, 1:nU)  = P.Nf * Su(2*i-1:2*i, :);
        Af(rows, nU+i)  = -1;
        bf(rows)        = P.b_poly - P.Nf*(Sx(2*i-1:2*i) - P.s_c);
    end
    A  = [A; Af];   b  = [b; bf];
    lb = [lb; zeros(Np,1)];   ub = [ub; inf(Np,1)];
end

%% 7. solve. Scale the speeds by qd_max so all variables are O(1) (H is ~1e7 otherwise)
Tz = [repmat(P.qd_max, Nc, 1); ones(numel(lb) - nU, 1)];
Hv = (Tz*Tz.') .* H;   Hv = (Hv + Hv.')/2;
fv = Tz .* f;
Av = A .* Tz.';
[v, ~, exitflag] = quadprog(Hv, fv, Av, b, [], [], lb./Tz, ub./Tz, [], P.qp_opts);

if exitflag > 0 && ~isempty(v)
    z = Tz .* v;
    U = reshape(z(1:nU), nu, Nc);
    slack = 0;  if P.use_fov, slack = max(z(nU+1:end)); end
else                                                   % solver failed: reuse the shifted old plan
    U = [st.U_plan(:, 2:end), st.U_plan(:, end)];
    slack = NaN;
end
U  = min(max(U, -P.qd_max), P.qd_max);
qd = U(:, 1);

%% 8. memory for the next call
st.U_plan  = U;
st.s_prev  = s;
st.u_prev  = qd;
st.Js_prev = Js;
info = struct('exitflag', exitflag, 'dhat', st.dhat, 'slack', slack);
end
