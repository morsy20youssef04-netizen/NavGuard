function [phi_cmd, radial_err] = orbit_guidance(pos, psi, Va, C, R, dir, cfg)
% ORBIT_GUIDANCE  Vector-field guidance for a circular loiter.
%
% Beard & McLain, Small Unmanned Aircraft, ch. 10.
% Builds a heading field that points tangentially on the circle and
% spirals in or out when off it.

g = cfg.env.g;

d    = pos - C;
dist = norm(d);
if dist < eps
    d = [R; 0];  dist = R;
end

ang_to_ac  = atan2(d(2), d(1));
radial_err = dist - R;

psi_d   = ang_to_ac + dir * (pi/2 + atan(cfg.guid.k_orbit * radial_err / R));
psi_err = wrap_pi(psi_d - psi);

phi_ff  = dir * atan(Va^2 / (g * R));       % steady-turn bank for radius R
phi_cmd = sat(phi_ff + cfg.guid.k_psi_orbit * psi_err, cfg.ac.phi_max);

end