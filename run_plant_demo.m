%% run_plant_demo.m — visual example: move the scissors, watch the camera image
% Open loop: no controller yet, so the camera stays still unless you give joint speeds qd.
% Each movement is one element of the struct array "mv"; run_simulations does the rest.
% Your partner's test script can build its own "mv" the same way and call run_simulations.
clear; close all;
system_params;                         % dt, s0, s_c, r, ...

%% lymph node waypoints [u v] in pixels (our choice; the paper does not give positions)
L0 = [960 540];                        % start = image centre (s0)
L1 = [1650 150];                       % all three sit outside the FoV circle,
L2 = [300  950];                       % so a still camera loses the scissors
L3 = [250  150];

%% movements
mv = struct('name', {}, 'd', {}, 'waypoints', {}, 'speed', {}, 'hold', {}, 'qd', {}, 'T_end', {});

mv(1).name  = "scissors still";
mv(1).T_end = 2;                                        % nothing moves: tip stays at s0

mv(2).name  = "straight drift right";
mv(2).d     = repmat([5 0], round(3/dt), 1);            % 5 px per step = 150 px/s for 3 s

mv(3).name      = "lymph nodes L0-L1-L2-L3-L1";
mv(3).waypoints = [L0; L1; L2; L3; L1];
mv(3).speed     = 300;                                  % [px/s]
mv(3).hold      = 1;                                    % [s] pause at each lymph node

%% run and show (pick which ones)
to_run  = 3;                                            % e.g. 1:3 for all
results = run_simulations(mv(to_run), Step = 3);        % add Video="videos" to save .mp4 files
