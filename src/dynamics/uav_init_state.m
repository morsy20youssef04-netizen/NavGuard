function x0 = uav_init_state(cfg)
% UAV_INIT_STATE  Trimmed initial state from the mission config.

ix = ng_state_idx();

x0 = zeros(ix.n, 1);
x0(ix.pn)  = cfg.mission.home(1);
x0(ix.pe)  = cfg.mission.home(2);
x0(ix.pd)  = -cfg.mission.alt0;
x0(ix.Va)  = cfg.ac.Va_trim;
x0(ix.psi) = cfg.mission.psi0;
x0(ix.gam) = 0;
x0(ix.phi) = 0;

end