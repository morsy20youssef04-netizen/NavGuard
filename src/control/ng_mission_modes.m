function m = ng_mission_modes()
% NG_MISSION_MODES  Numeric codes for the mission state machine.

m.WAYPOINT = 1;
m.LOITER   = 2;
m.RTH      = 3;   % reserved for Stage 5: return home on loss of integrity

end