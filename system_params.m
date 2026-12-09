%% params.m — shared parameter file (plant + controller)
% FILE ALREADY REFERENCED IN MODEL PROPERTIES
% References paper for values, and equations and lists sources/justification of values

%% Timing
dt = 1/30;            % [s] sampling period δt (Eq. 6). Justification: see shared doc

%% Initial condition
q0 = [0; -pi/2; pi/2; -pi/2; -pi/2; 0];   % [rad] "tool down" pose. Justification: see shared doc

%% Robot Arm
ur5 = loadrobot("universalUR5", "DataFormat", "column");

% Laparoscope/camera attachment
L_scope = 0.30;     % [m] flange -> camera. Source: within typical laproscope length range
%example reference of typical equipment: https://www.medwrench.com/equipment/10830/stryker-ideal-eyes

% Camera body at the laproscope tip, along the flange z-axis (NOT in paper)
cam = rigidBody("camera");
setFixedTransform(cam.Joint, trvec2tform([0 0 L_scope]));
addBody(ur5, cam, "tool0");

%% Camera intrinsics (Eqs. 3-4)
img_w = 1920;         % [px] image width.  Source: Full HD width (Standard)
img_h = 1080;         % [px] image height. Source: Full HD height (Standard)
FoV = 70;           % [deg] field of view angle. Source: The following lists a conventional FoV used in standard laparoscopy "https://www.springermedicine.com/cholecystectomy/laparoscopy/comparing-a-novel-wide-field-of-view-laparoscope-with-convention/26071320"
fx = (img_w/2)/tand(FoV/2);            % [px] focal length x. Source: geometry of the camera
fy = fx;            % [px] focal length y. Source: square pixels give equal vertical/horizontal focal lengths
u0 =  960;            % [px] principal point u. Source: decides tool begins in the center
v0 = 540;            % [px] principal point v. Source: decides tool begins in the center
s0    = [u0; v0];  % [px] tip starts at image centre. 

%% Depth (Eq. 3)
depth = 0.08;              % [m] target depth d in camera frame. Source:Copies ref [27] assumes the tool has a fixed depth

%% Disturbance / noise (Eq. 6) 
Bd    = eye(2);    % NOT in paper: simplest choice
w_k   = [0; 0];    % [px] noise. 0 = deterministic (Sec. IV-A std 0.001, later)
depth_plant = 0.04;         % Disturbance causes plant to have different constant depth
%%Plant Model Error - Not directly in paper but related
pert = 0.10;                  % 0 = plant identical to the controller's model
ur5_plant = copy(ur5);
names = ur5_plant.BodyNames;
for i = 1:numel(names)
    if strcmp(names{i}, 'camera'), continue; end     % scope length is ours, not a robot parameter
    b = getBody(ur5_plant, names{i});
    T = b.Joint.JointToParentTransform;
    if norm(T(1:3,4)) == 0, continue; end
    jnt = copy(b.Joint);
    T(1:3,4) = (1 + pert) * T(1:3,4);               % every link offset 10% longer
    setFixedTransform(jnt, T);
    replaceJoint(ur5_plant, names{i}, jnt);
end

%% FoV safe set (Eq. 8)
s_c = [960,540];           % [px] 2x1 FoV centre. Source: based on dimensions of 2D plane for largest circle FoV
r   = 540;           % [px] FoV radius. Source: based on dimensions of 2D plane for largest circle FoV

%%% Controller Variables
use_controller = 0; % 0 = open loop, no feedback, no control. % 1 = MPC Controller
sigma_w        = 0;
sigma_meas     = 0;
noise_seed     = 0;