function D = get_deepc_controller(opts)
%GET_DEEPC_CONTROLLER  Make sure the trained DeePC controller D exists for deepc_block.
%
%   D = get_deepc_controller()               reuse D from the base workspace if present, else train
%   D = get_deepc_controller(Rebuild=true)   always retrain (after a plant change: run find_n.m first)
%
%   deepc_block (called by the Controller block when use_controller = 2) reads D from the base
%   workspace. Training runs DeePC_Controller/deepc_build.m, which starts with "clear"; it is run
%   inside a local function here, so that clear only empties that function's workspace, not yours.
%   It also checks that System_Model's Controller block and InitFcn know about deepc_block.

arguments
    opts.Rebuild (1,1) logical = false
end

check_model();
if ~opts.Rebuild && evalin('base', 'exist(''D'', ''var'')')
    D = evalin('base', 'D');
    fprintf('DeePC: using the trained controller D already in the workspace (Rebuild=true retrains).\n');
    return
end
fprintf('DeePC: training with deepc_build.m (records data through System_Model, open loop)...\n');
D = train();
assignin('base', 'D', D);
end

function D = train()
deepc_build;                       % script: creates D in THIS function's workspace
end

function check_model()
load_system('System_Model');
assert(contains(get_param('System_Model', 'InitFcn'), 'deepc_block'), ...
       ['System_Model''s InitFcn must also reset DeePC: ' ...
        'change it to "system_params; clear mpc_block deepc_block".']);
ok = false;
charts = find(sfroot, '-isa', 'Stateflow.EMChart');
for c = charts(:)'
    if startsWith(c.Path, 'System_Model/') && contains(c.Script, 'deepc_block'), ok = true; end
end
assert(ok, ['The Controller block in System_Model does not call deepc_block yet. ' ...
            'Update its code so that use_controller == 2 calls deepc_block (see README_controller.md).']);
end
