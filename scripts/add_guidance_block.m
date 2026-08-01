function add_guidance_block()
% ADD_GUIDANCE_BLOCK  Close the loop on the NavGuard plant model.
%
% Adds a Mux that gathers the seven states, a MATLAB Function block that
% runs guidance and the autopilot, and the wiring back to the plant inputs.
%
% The Mux order matches ng_state_idx, so the vector reaching the guidance
% code is identical to the .m state vector.

mdl = 'navguard_plant';

if ~bdIsLoaded(mdl)
    open_system(fullfile('models', mdl));
end

% --- Mux: seven states into one vector -------------------------------
add_block('simulink/Signal Routing/Mux', [mdl '/state_mux'], ...
    'Inputs', '7', 'Position', [900, 300, 910, 640]);

add_line(mdl, 'int_pn/1',  'state_mux/1', 'autorouting', 'on');
add_line(mdl, 'int_pe/1',  'state_mux/2', 'autorouting', 'on');
add_line(mdl, 'int_pd/1',  'state_mux/3', 'autorouting', 'on');
add_line(mdl, 'int_Va/1',  'state_mux/4', 'autorouting', 'on');
add_line(mdl, 'int_psi/1', 'state_mux/5', 'autorouting', 'on');
add_line(mdl, 'int_gam/1', 'state_mux/6', 'autorouting', 'on');
add_line(mdl, 'int_phi/1', 'state_mux/7', 'autorouting', 'on');

% --- The guidance block ----------------------------------------------
% Runs at 20 Hz with its output held between updates - the same zero-order
% hold as run_navguard.m, and the same rate as a real flight computer.
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [mdl '/guidance'], 'Position', [960, 420, 1060, 500]);

ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/guidance']);
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime  = 'cfg.sim.dt*cfg.sim.guid_decim';

add_line(mdl, 'state_mux/1', 'guidance/1', 'autorouting', 'on');

% --- Close the loop back to the plant inputs -------------------------
% The plant Inports become internal signals, so replace them with the
% guidance outputs.
% Deleting a block leaves its wires behind, so remove the lines first.
delete_line(mdl, 'phi_cmd/1', 'err_phi/1');
delete_line(mdl, 'gam_cmd/1', 'err_gam/1');
delete_line(mdl, 'Va_cmd/1',  'err_Va/1');

delete_block([mdl '/phi_cmd']);
delete_block([mdl '/gam_cmd']);
delete_block([mdl '/Va_cmd']);

% add_line(mdl, 'guidance/1', 'err_phi/1', 'autorouting', 'on');
% add_line(mdl, 'guidance/2', 'err_gam/1', 'autorouting', 'on');
% add_line(mdl, 'guidance/3', 'err_Va/1',  'autorouting', 'on');
save_system(mdl);

fprintf('Guidance block added. Now paste the block code (see chat).\n');

end