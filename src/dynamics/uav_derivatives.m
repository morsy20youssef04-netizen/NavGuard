function xdot = uav_derivatives(x, u, cfg)
% UAV_DERIVATIVES  State derivative of the coordinated-turn UAV model.

ix = ng_state_idx();
g  = cfg.env.g;

Va  = max(x(ix.Va), cfg.ac.Va_min);
psi = x(ix.psi);
gam = x(ix.gam);
phi = x(ix.phi);

Va_cmd  = sat(u.Va_cmd,  cfg.ac.Va_min, cfg.ac.Va_max);
phi_cmd = sat(u.phi_cmd, cfg.ac.phi_max);
gam_cmd = sat(u.gam_cmd, cfg.ac.gam_max);

Va_dot  = sat((Va_cmd  - x(ix.Va)) / cfg.ac.tau_Va,  cfg.ac.accel_max);
phi_dot = sat((phi_cmd - phi)      / cfg.ac.tau_phi, cfg.ac.p_max);
gam_dot = sat((gam_cmd - gam)      / cfg.ac.tau_gam, cfg.ac.q_max);

cg = cos(gam);  sg = sin(gam);
cp = cos(psi);  sp = sin(psi);

psi_dot = g * tan(phi) / Va;

xdot = zeros(ix.n, 1);
xdot(ix.pn)  =  x(ix.Va) * cg * cp;
xdot(ix.pe)  =  x(ix.Va) * cg * sp;
xdot(ix.pd)  = -x(ix.Va) * sg;
xdot(ix.Va)  =  Va_dot;
xdot(ix.psi) =  psi_dot;
xdot(ix.gam) =  gam_dot;
xdot(ix.phi) =  phi_dot;

end