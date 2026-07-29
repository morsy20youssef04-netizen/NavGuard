function [phi_cmd, xtrack, eta] = l1_guidance(pos, psi, Va, A, B, cfg)
% L1_GUIDANCE  Nonlinear L1 path following between two waypoints.
%
%   pos  [North; East] aircraft position, m
%   psi  heading, rad
%   Va   airspeed, m/s
%   A    [North; East] leg start
%   B    [North; East] leg end
%
% Park, Deyst & How (2004). Same family used by ArduPilot and PX4.

g  = cfg.env.g;

L1 = sat(cfg.guid.L1_gain * Va, cfg.guid.L1_min, cfg.guid.L1_max);

% --- Geometry of the leg ----------------------------------------------
ab = B - A;
if norm(ab) < eps
    u = [cos(psi); sin(psi)];      % degenerate leg: hold heading
else
    u = ab / norm(ab);             % unit vector along the path
end

d      = pos - A;
s      = d.' * u;                  % how far along the path we are
xtrack = cross2(u, d);             % signed sideways error, + = right of path

% --- The aim point, L1 ahead on the path ------------------------------
if abs(xtrack) >= L1
    ref = A + u * s;               % too far off for the circle to reach
else                               % the path: aim at the closest point
    ds  = sqrt(L1^2 - xtrack^2);
    ref = A + u * (s + ds);
end

% --- The L1 law --------------------------------------------------------
L1_vec = ref - pos;
v_hat  = [cos(psi); sin(psi)];

eta = atan2(cross2(v_hat, L1_vec), v_hat.' * L1_vec);

a_lat   = 2 * Va^2 / max(L1, eps) * sin(eta);
phi_cmd = sat(atan(a_lat / g), cfg.ac.phi_max);

end