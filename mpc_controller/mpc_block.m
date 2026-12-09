function out = mpc_block(s, q)
%MPC_BLOCK  Controller entry point for the Controller block in System_Model.slx.
%
%   qd  = mpc_block(s, q)   called every step by the Controller block (extrinsic), when use_controller = 1
%   log = mpc_block()       after a simulation: per-step exitflag, solve time and dhat
%
%   Choose the controller with  mpc_variant = "visibility";  in the base workspace:
%   "none" (camera still), "tracking", "tracking_fov" or "visibility".
%   The model's InitFcn must run  clear mpc_block  so every simulation starts with fresh memory.
%   (Not in system_params: mpc_params calls system_params, which would clear this function mid-call.)
persistent P st variant LOG
if nargin == 0, out = LOG; return; end

if isempty(variant)                                    % first call of this simulation
    variant = "tracking";
    if evalin('base', 'exist(''mpc_variant'', ''var'')'), variant = string(evalin('base', 'mpc_variant')); end
    if variant ~= "none", P = mpc_params(variant); end
    st  = [];
    LOG = struct('exitflag', zeros(1,0), 'solve_time', zeros(1,0), 'dhat', zeros(2,0));
end

if variant == "none"
    out = zeros(6, 1);
    return
end

t0 = tic;
[out, st, info] = mpc_step(s, q, st, P);
LOG.solve_time(end+1) = toc(t0);
LOG.exitflag(end+1)   = info.exitflag;
LOG.dhat(:, end+1)    = info.dhat;
end
