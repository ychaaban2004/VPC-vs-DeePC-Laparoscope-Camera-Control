addpath('mpc_controller');
P  = mpc_params("tracking");
s  = P.s0 + [200; -100];                    % tool 200 px right, 100 px up of centre
[qd, st, info] = mpc_step(s, P.q0, [], P);
info.exitflag                                % expect 1
qd.'                                         % expect nonzero, every entry within ±0.2
Js = image_jacobian(s, P.q0, P.robot, P);
(P.dt*Js*qd).'

%%%

rng(1);
rt = perturb_robot(P.robot, 0.10);
T_nom  = getTransform(P.robot, P.q0, 'camera');
T_true = getTransform(rt,      P.q0, 'camera');
norm(T_true(1:3,4) - T_nom(1:3,4))           % expect a few cm, not 0
T_nom2 = getTransform(P.robot, P.q0, 'camera');
norm(T_nom2(1:3,4) - T_nom(1:3,4))           % expect exactly 0: the nominal robot was not modified

%%%

check_plant_replica();

%%%

run_mpc_demo();