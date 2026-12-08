function qd = mpc_block(s, q)
%MPC_BLOCK  Wrapper for calling the controller from a Simulink MATLAB Function block.
%
%   In the MATLAB Function block (inputs s (2x1), q (6x1); output qd (6x1)):
%       function qd = Controller(s, q)
%       coder.extrinsic('mpc_block');
%       qd = zeros(6,1);
%       qd = mpc_block(s, q);
%
%   Choose the variant with  mpc_variant = "visibility";  in the base workspace.
%   Reset the controller memory before every simulation:  clear mpc_block
persistent P st
if isempty(P)
    variant = "tracking";
    if evalin('base', 'exist(''mpc_variant'', ''var'')'), variant = evalin('base', 'mpc_variant'); end
    P  = mpc_params(variant);
    st = [];
end
[qd, st] = mpc_step(s, q, st, P);
end
