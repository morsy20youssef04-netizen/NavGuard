function [phi_cmd, gam_cmd, Va_cmd] = navguard_step(x)
% NAVGUARD_STEP  One guidance + autopilot update, for the Simulink model.
%
% Wraps the Stage 1 mission manager and autopilot so the Simulink model can
% call them. Mission state lives in a persistent variable here, because a
% Simulink block has nowhere to hand state back to between calls.
%
% Call "clear navguard_step" before each simulation run, or the mission
% state from the previous run carries over.

persistent mission cfg

if isempty(cfg)
    cfg     = ng_config();
    mission = mission_init(cfg);
end

[mission, guid] = mission_manager(x, mission, cfg);
u = autopilot(x, guid, cfg);

phi_cmd = u.phi_cmd;
gam_cmd = u.gam_cmd;
Va_cmd  = u.Va_cmd;

end