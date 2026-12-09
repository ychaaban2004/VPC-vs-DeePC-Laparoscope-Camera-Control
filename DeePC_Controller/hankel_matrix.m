function H = hankel_matrix(w, L)
%HANKEL_MATRIX  Block-Hankel matrix with L block rows.
%   w : k x T signal, one column per time step
%   H : (k*L) x (T-L+1). Column j is the window w_j, ..., w_{j+L-1} stacked into one vector.
[k, T] = size(w);
H = zeros(k*L, T-L+1);
for i = 1:L
    H((i-1)*k + (1:k), :) = w(:, i : i+T-L);          % block row i = the signal shifted by i-1 steps
end
end
