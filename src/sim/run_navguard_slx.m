function log = run_navguard_slx(cfg)
% RUN_NAVGUARD_SLX  Run the Simulink plant model and return a Stage 1 log.
%
%   log = run_navguard_slx(cfg)
%
% Mirrors run_navguard(cfg) so the two implementations are interchangeable:
% same input, same output fields. Anything written against one works with
% the other, which is what makes the cross-verification a one-line swap.
%
% Handles the two things that are easy to forget and fail silently:
%   - cfg must exist in the base workspace, because Simulink resolves block
%     parameters like 'cfg.sim.dt' there, not in this function's scope
%   - navguard_step holds mission state in a persistent variable, so it
%     must be cleared or this run continues where the last one stopped

mdl = 'navguard_plant';

if ~bdIsLoaded(mdl)
    load_system(fullfile('models', mdl));
end

% Simulink looks up block parameters in the base workspace.
assignin('base', 'cfg', cfg);

% Reset the guidance state machine.
clear navguard_step

out = sim(mdl, 'StopTime', num2str(cfg.sim.t_end));

% --- Repackage into the same shape run_navguard returns ---------------
ix = ng_state_idx();

log.t = out.tout.';
log.x = out.x_slx.';

log.north = log.x(ix.pn, :);
log.east  = log.x(ix.pe, :);
log.alt   = -log.x(ix.pd, :);
log.Va    = log.x(ix.Va, :);
log.psi   = log.x(ix.psi, :);
log.gam   = log.x(ix.gam, :);
log.phi   = log.x(ix.phi, :);

log.N   = numel(log.t);
log.cfg = cfg;

end