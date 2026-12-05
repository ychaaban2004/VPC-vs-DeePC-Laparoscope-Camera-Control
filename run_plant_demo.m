%% run_plant_demo.m — drive the plant (System_Model) with a chosen joint-speed input and visualise it
% Open loop: no controller yet. The joint speeds q̇(k) are written here instead of coming from MPC.
% The model file is not modified: the input is passed in through Simulink.SimulationInput.
clear; close all;
system_params;                 % same values the model's InitFcn loads

%% 1) choose the input  q̇(k)  [rad/s], one row per sample
T_end   = 4;                   % [s] simulation length
t       = (0:dt:T_end)';
N       = numel(t);
profile = "wrist_wave";        % "still" | "base_turn" | "wrist_wave" | "custom"

qd = zeros(N, 6);
switch profile
    case "still"               % arm still: tip must stay at s0
    case "base_turn"           % joint 1 at constant speed: camera sweeps sideways, tip leaves the image
        qd(:,1) = 0.05;
    case "wrist_wave"          % joints 5 and 2 oscillate: tip moves around inside the image
        qd(:,5) = 0.10*sin(2*pi*0.4*t);
        qd(:,2) = 0.30*cos(2*pi*0.4*t);
    case "custom"
        % qd(:,j) = ... ;      % write your own here
end

%% 2) simulate the plant
in  = Simulink.SimulationInput('System_Model');
in  = in.setExternalInput([t qd]);                      % feeds the JOINT SPEEDS inport
in  = in.setModelParameter('StopTime', num2str(T_end), 'SaveOutput', 'on', ...
                           'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
out = sim(in);

q_sig = out.yout{1}.Values;                             % port 1: joint angles q(k)
s_sig = out.yout{2}.Values;                             % port 2: tip pixel s(k)
tq = q_sig.Time;
q  = reshape(q_sig.Data, [], 6);
s  = squeeze(s_sig.Data);                               % may come out 2 x N
if size(s,1) == 2 && size(s,2) ~= 2, s = s.'; end       % make it N x 2

%% 3) time plots
figure('Name', 'Plant signals', 'Color', 'w');
subplot(3,1,1); plot(tq, qd(1:numel(tq),:)); grid on; ylabel('q̇ [rad/s]'); title('Input: joint speeds');
legend('j1','j2','j3','j4','j5','j6', 'Orientation', 'horizontal', 'Location', 'best');
subplot(3,1,2); plot(tq, q); grid on; ylabel('q [rad]'); title('Output: joint angles q(k)');
subplot(3,1,3); plot(tq, s(:,1), tq, s(:,2)); grid on; hold on;
yline([0 img_h], ':', {'v = 0','v = img\_h'}); yline(img_w, ':', 'u = img\_w');
ylabel('pixel'); xlabel('t [s]'); legend('u', 'v', 'Location', 'northwest'); title('Output: tip pixel s(k)');

%% 4) animation: robot (3D) + camera image (2D)
visualize_plant(tq, q, s, Step = 2);                    % add Video="demo.mp4" to save a video
