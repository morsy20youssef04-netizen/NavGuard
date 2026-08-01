function add_logging()
% ADD_LOGGING  Send the muxed state vector to the workspace.
%
% One To Workspace block on the state_mux output captures all seven states
% at once, in ng_state_idx order - so the result lines up element-for-
% element with log.x from run_navguard.m.

mdl = 'navguard_plant';

if ~bdIsLoaded(mdl)
    open_system(fullfile('models', mdl));
end

add_block('simulink/Sinks/To Workspace', [mdl '/state_log'], ...
    'VariableName', 'x_slx', ...
    'SaveFormat',   'Array', ...
    'Position',     [960, 300, 1010, 330]);

add_line(mdl, 'state_mux/1', 'state_log/1', 'autorouting', 'on');

save_system(mdl);

fprintf('Logging added: states go to the variable x_slx\n');

end