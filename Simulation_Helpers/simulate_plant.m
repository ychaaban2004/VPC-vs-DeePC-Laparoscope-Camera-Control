function y = simulate_plant(u, d)
%SIMULATE_PLANT  Run System_Model.slx from rest with the given inputs (no controller).
%   u : 6 x N joint speeds [rad/s]          (input 1)
%   d : 2 x N scissor push [px per step]    (input 2)
%   y : 8 x (N+1) outputs y_0 ... y_N, with y = [tip pixel s; joint angles q]
system_params;                                        % dt
N   = size(u, 2);
in  = Simulink.SimulationInput("System_Model");
in  = in.setExternalInput([(0:N)'*dt, [u zeros(6,1)]', [d zeros(2,1)]']);
in  = in.setModelParameter('StopTime', sprintf('%.15g', N*dt), 'SaveOutput', 'on', ...
                           'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
out = sim(in);
q = out.yout{1}.Values.Data;                          % N x 6, or 6 x 1 x N depending on the model
if ndims(q) == 3, q = reshape(q, 6, []); else, q = q'; end
s = reshape(squeeze(out.yout{2}.Values.Data), 2, []);
y = [s; q];
end
