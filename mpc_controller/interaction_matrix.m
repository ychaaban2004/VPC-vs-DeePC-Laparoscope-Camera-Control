function Ls = interaction_matrix(s, P)
%INTERACTION_MATRIX  Wang Eqs. 3-4 (Chaumette & Hutchinson 2006): image velocity per unit
%   camera velocity [v; w] in the camera frame. Identical to the plant's INTERACTION MATRIX block.
uh = s(1) - P.u0;
vh = s(2) - P.v0;
d  = P.depth;
Ls = [ -P.fx/d,        0,  uh/d,  uh*vh/P.fy,         -(P.fx + uh^2/P.fx),  P.fx*vh/P.fy;
             0,  -P.fy/d,  vh/d,  P.fy + vh^2/P.fy,   -uh*vh/P.fx,          -P.fy*uh/P.fx ];
end
