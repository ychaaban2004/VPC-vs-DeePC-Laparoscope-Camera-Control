%% run_deepc.m — build DeePC, then let it follow the surgeon in Simulink (DeePC_Model.slx)
% DeePC_Model = DeePC block + your plant (System_Model.slx, used as a block).
% Every step: System_Model sends the tip pixel s and joint angles q to DeePC, DeePC sends back joint speeds.
% If the plant changed, run DeePC_Controller/find_n.m first.
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'System'), fullfile(root, 'DeePC_Controller'), fullfile(root, 'Simulation_Helpers'));
deepc_build;                                                         % creates D (clears the workspace first)

%% 1. Surgeon path: same as run_simulation.m
waypoints = [960 540; 1650 150; 300 950; 250 150; 1650 150];         % start -> L1 -> L2 -> L3 -> L1 [px] (our choice)
d_surgeon = make_movement(waypoints, 300, dt, Hold = 1);             % 300 px/s, 1 s pause at each point
N_steps   = size(d_surgeon, 1);

%% 2. Run the closed loop
% Setting on the plant: q(k) and s(k) do not depend on qdot(k), so this is not an algebraic loop.
% Changed in memory only; System_Model.slx is not saved.
load_system('System_Model');
was_dirty = get_param('System_Model', 'Dirty');
set_param('System_Model', 'ModelReferenceMinAlgLoopOccurrences', 'on');
set_param('System_Model', 'Dirty', was_dirty);
in  = Simulink.SimulationInput("DeePC_Model");
in  = in.setExternalInput([(0:N_steps)'*dt, [d_surgeon; 0 0]]);      % [time, scissor push]
in  = in.setModelParameter('StopTime', sprintf('%.15g', N_steps*dt));
in = in.setVariable('sigma_w', 0);      % 
in = in.setVariable('sigma_meas', 0);   % measurement noise
in = in.setVariable('noise_seed', 1);
out = sim(in);
t_sim = out.yout{1}.Values.Time;
q_sim = out.yout{1}.Values.Data;   if ndims(q_sim) == 3, q_sim = permute(q_sim, [3 1 2]); end     % N x 6
s_sim = out.yout{2}.Values.Data;   if ndims(s_sim) == 3, s_sim = permute(s_sim, [3 1 2]); end     % N x 2
u_sim = out.yout{3}.Values.Data;   if ndims(u_sim) == 3, u_sim = permute(u_sim, [3 1 2]); end     % N x 6

%% 3. Scores
dist = vecnorm(s_sim - s_c, 2, 2);                                   % tip distance from the image centre
fprintf('\nDeePC closed loop: in view %.1f %%, average (RMS) distance %.1f px, max %.1f px\n', ...
        100*mean(dist <= r), sqrt(mean(dist.^2)), max(dist));

%% 4. Plots
figure('Color', 'w', 'Name', 'DeePC closed loop');
subplot(2,1,1); plot(t_sim, dist); grid on; ylabel('distance [px]'); title('Tip distance from the image centre');
subplot(2,1,2); plot(t_sim, u_sim); grid on; ylabel('joint speed [rad/s]'); xlabel('t [s]'); title('Joint speeds sent by DeePC');

%% 5. Animate, drawn with the plant's true arm and depth
view_params = struct('ur5', ur5_plant, 'depth', depth_plant, 'fx', fx, 'fy', fy, 'u0', u0, 'v0', v0, ...
                     'img_w', img_w, 'img_h', img_h, 's_c', s_c, 'r', r, 'dt', dt);
visualize_plant(t_sim, q_sim, s_sim, Params = view_params, Step = 3);
