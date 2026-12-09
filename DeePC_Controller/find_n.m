%% find_n.m — find the number of states n from data, then save it in controller_params.m
% RUN THIS FIRST, then deepc_build.m. Run it again whenever the plant changes.
clear; close all;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(here, root, fullfile(root, 'System'), fullfile(root, 'Simulation_Helpers'));
system_params; controller_params;

%% 1. Gaussian joint speeds into the Simulink model (scissors still)
rng(seed);
u_data = sigma_u * randn(m, T_data);                  % u_0 ... u_{T-1}
y_data = simulate_plant(u_data, zeros(2, T_data));    % y_0 ... y_T
y_data = y_data(:, 2:end) - [s_d; q0];                % u_t first shows up in y_{t+1}; measure from the target

%% 2. Hankel matrix, with the window for the largest n we look for
L_test = T_fut*m + n_max;
u_sc = u_data / std(u_data(:));                       % same scale for rad/s, pixels and rad,
y_sc = y_data ./ std(y_data, 0, 2);                   % otherwise the pixels hide everything else
H = [hankel_matrix(u_sc, L_test); hankel_matrix(y_sc, L_test)];

%% 3. Singular values: rank(H) = m*L + n, so the big drop comes after number m*L + n
[~, S, ~] = svd(H, 'econ');
sv    = diag(S);
n_try = n_min:n_max;
drop  = sv(m*L_test + n_try) ./ sv(m*L_test + n_try + 1);   % how much the next value falls, for each n
[big, k] = max(drop);
n_found  = n_try(k);
fprintf('Biggest drop: %.1f times, after singular value m*L + n = %d + %d\n', big, m*L_test, n_found);
if big < 5, warning('The drop is not clear. Look at the plot before trusting n.'); end

figure('Color', 'w');
semilogy(sv, '.', 'MarkerSize', 12); hold on; grid on;
xline(m*L_test + n_found + 0.5, 'r--', sprintf('m L + n, n = %d', n_found));
xlim([m*L_test - 15, m*L_test + 40]);
xlabel('index'); ylabel('singular value'); title('Singular values of H');

%% 4. Save n in controller_params.m
file = which('controller_params.m');                  % works wherever the file is kept
txt  = fileread(file);
new  = regexprep(txt, '(?<=\nn = )\d+(?=;)', num2str(n_found), 'once');
assert(~isempty(regexp(new, sprintf('\\nn = %d;', n_found), 'once')), 'Line "n = ...;" not found in controller_params.m');
fid = fopen(file, 'w', 'n', 'UTF-8');  fwrite(fid, new, 'char');  fclose(fid);
clear controller_params                               % make MATLAB reread the file
fprintf('Saved n = %d in controller_params.m\n', n_found);
