function S = skew(v)
% SKEW  Skew-symmetric matrix such that skew(a)*b == cross(a,b).
%
% Cross products appear constantly in rotational dynamics, and matrix form
% is what lets them sit inside the state transition matrix.

S = [    0, -v(3),  v(2); ...
    v(3),     0, -v(1); ...
    -v(2),  v(1),     0];

end