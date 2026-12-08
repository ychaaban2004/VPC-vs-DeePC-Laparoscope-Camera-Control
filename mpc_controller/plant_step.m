function [s_next, q_next] = plant_step(s, q, qd, d_res, w, robot, P)
%PLANT_STEP  MATLAB copy of System_Model, one step (for fast tuning and Monte Carlo runs).
%
%   s(k+1) = s(k) + dt*J_s(q,s)*qd(k) + B_d*(d_res(k) + w(k))     (Wang Eq. 6)
%   q(k+1) = q(k) + dt*qd(k)
%
%   robot : the TRUE robot (e.g. from perturb_robot); the controller keeps the nominal one.
%   Run check_plant_replica once to confirm this matches the Simulink model.
s = s(:);  q = q(:);  qd = qd(:);
Js     = image_jacobian(s, q, robot, P);
s_next = s + P.dt*Js*qd + P.Bd*(d_res(:) + w(:));
q_next = q + P.dt*qd;
end
