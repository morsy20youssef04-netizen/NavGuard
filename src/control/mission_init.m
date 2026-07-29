function mission = mission_init(cfg)
% MISSION_INIT  Starting state of the mission manager.

MODE = ng_mission_modes();

mission.mode      = MODE.WAYPOINT;
mission.wp_idx    = 1;
mission.leg_start = cfg.mission.home(:);
mission.orbit_ctr = [0; 0];
mission.complete  = false;

end