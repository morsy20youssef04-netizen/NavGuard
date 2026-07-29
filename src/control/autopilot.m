function u = autopilot(x, guid, cfg)
% AUTOPILOT  Turn guidance commands into inner-loop demands.
%
% Lateral: bank command passes through from the guidance law.
% Vertical: altitude error -> climb rate -> flight path angle.

ix = ng_state_idx();

h  = -x(ix.pd);
Va = max(x(ix.Va), cfg.ac.Va_min);

h_err    = guid.h_cmd - h;
hdot_cmd = sat(cfg.ap.K_h * h_err, cfg.ac.climb_rate_max);

% Keep the asin argument inside its domain and inside what's achievable
sin_gam = sat(hdot_cmd / Va, 0.99 * sin(cfg.ac.gam_max));
gam_cmd = asin(sin_gam);

u.phi_cmd = sat(guid.phi_cmd, cfg.ac.phi_max);
u.gam_cmd = sat(gam_cmd,      cfg.ac.gam_max);
u.Va_cmd  = sat(guid.Va_cmd,  cfg.ac.Va_min, cfg.ac.Va_max);

end