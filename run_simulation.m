%% run_simulation.m — demo of the plant (System_Model.slx): robot and surgeon moving, no controller
clear; close all;
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'System'), fullfile(root, 'DeePC_Controller'), fullfile(root, 'Simulation_Helpers'));
system_params;

%% 1. Pick a trial
trial = "both";                 % "surgeon" = only the scissors move
                                % "robot"   = only the arm moves
                                % "both"    = both move

%% 2. Surgeon: pixels the scissors move each step (input 2)
waypoints = [960 540; 1650 150; 300 950; 250 150; 1650 150];    % start -> L1 -> L2 -> L3 -> L1 [px] (our choice)
d    = make_movement(waypoints, 300, dt, Hold = 1);             % 300 px/s, 1 s pause at each point
N    = size(d, 1);                                         % number of steps

%% 3. Robot: joint speeds each step (input 1) [rad/s]
t_in = (0:N-1)' * dt;
qd   = zeros(N, 6);
qd(:,1) = 0.01 * cos(1.0*t_in);                            % base: slow sway
qd(:,5) = 0.02 * cos(1.5*t_in);                            % wrist: slow tilt
qd(:,6) = 0.30 * cos(0.8*t_in);                            % camera: roll

if trial == "surgeon", qd(:) = 0; end
if trial == "robot",   d(:)  = 0; end

%% 4. Run the Simulink model
in  = Simulink.SimulationInput("System_Model");
in  = in.setExternalInput([(0:N)'*dt, [qd; zeros(1,6)], [d; zeros(1,2)]]);     % [time, input 1, input 2]
in  = in.setModelParameter('StopTime', sprintf('%.15g', N*dt), 'SaveOutput', 'on', ...
                           'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
out = sim(in);
t = out.yout{1}.Values.Time;
q = out.yout{1}.Values.Data;                               % joint angles [rad], N x 6
if ndims(q) == 3, q = permute(q, [3 1 2]); end
s = reshape(squeeze(out.yout{2}.Values.Data), 2, []).';    % tip pixel [u v]

%% 5. Animate, drawn with the plant's true arm and depth
view_params = struct('ur5', ur5_plant, 'depth', depth_plant, 'fx', fx, 'fy', fy, 'u0', u0, 'v0', v0, ...
                     'img_w', img_w, 'img_h', img_h, 's_c', s_c, 'r', r, 'dt', dt);
visualize_plant(t, q, s, Params = view_params, Step = 3);
