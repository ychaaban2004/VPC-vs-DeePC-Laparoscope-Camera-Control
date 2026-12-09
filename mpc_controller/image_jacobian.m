function Js = image_jacobian(s, q, robot, P)
%IMAGE_JACOBIAN  J_s = L_s * W(q) * J_r(q)  (Wang Eq. 5, with the plant's frame conversion W).
%
%   robot : the controller's prediction model, i.e. the NOMINAL robot (P.robot).
%   (The plant in System_Model computes the same quantity with its own blocks, using
%   ur5_plant and depth_plant instead of ur5 and depth.)
%   Same computation as the plant's ARM JACOBIAN and IMAGE JACOBIAN blocks.
Jr = geometricJacobian(robot, q(:), char(P.cam_body));   % 6x6, rows [w; v], base frame
T  = getTransform(robot, q(:), char(P.cam_body));        % camera pose in the base frame
R  = T(1:3, 1:3);
W  = [zeros(3), R.'; R.', zeros(3)];                     % base [w; v] -> camera [v; w]
Js = interaction_matrix(s, P) * W * Jr;
end
