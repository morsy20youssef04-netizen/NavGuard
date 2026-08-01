function build_navguard_plant()
% BUILD_NAVGUARD_PLANT  Construct the NavGuard plant model programmatically.
%
%   >> startup_navguard
%   >> cfg = ng_config();
%   >> build_navguard_plant
%
% Builds models/navguard_plant.slx from scratch: the same seven-state
% coordinated-turn aircraft implemented in uav_derivatives.m, drawn as
% blocks instead of typed as equations.
%
% Why a build script instead of clicking:
%   - .slx is binary, so git cannot diff it. This script is text, so the
%     model's construction is reviewable and version controlled.
%   - The model can be rebuilt from nothing if it is corrupted or lost.
%   - Blocks are named explicitly, so there is no ambiguity about which
%     Gain belongs to which channel.
%
% Outport order deliberately matches ng_state_idx, so the Simulink output
% vector lines up element-for-element with the .m state vector. That is
% what makes the Step 2.7 cross-verification a one-line comparison.

mdl = 'navguard_plant';

%% ---------- Phase 1: create an empty model -------------------------
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end

new_system(mdl);
open_system(mdl);

% Solver: ode4 is classical fourth-order Runge-Kutta, the same algorithm
% as rk4_step.m. Fixed-step, because real flight computers run on a clock
% and because variable steps cannot be compared sample-for-sample against
% the .m implementation.
set_param(mdl, 'SolverType',  'Fixed-step');
set_param(mdl, 'Solver',      'ode4');
set_param(mdl, 'FixedStep',   'cfg.sim.dt');
set_param(mdl, 'StopTime',    'cfg.sim.t_end');

fprintf('Phase 1: empty model created, ode4 fixed-step\n');

%% ---------- Phase 2: the three inner-loop lag channels --------------
% Each channel is the block form of one line from uav_derivatives.m:
%   phi_dot = sat((phi_cmd - phi) / tau_phi, p_max)
%
% The integrator is the state. Everything before it computes a rate; the
% integrator accumulates that rate into a value; the feedback wire closes
% the loop so the error shrinks as the state approaches the command.

lag_channel(mdl, 'phi', 1, 60,  '1/cfg.ac.tau_phi', 'cfg.ac.p_max',     '0');
lag_channel(mdl, 'gam', 2, 180, '1/cfg.ac.tau_gam', 'cfg.ac.q_max',     '0');
lag_channel(mdl, 'Va',  3, 300, '1/cfg.ac.tau_Va',  'cfg.ac.accel_max', 'cfg.ac.Va_trim');

fprintf('Phase 2: three lag channels built\n');

%% ---------- Phase 3: coordinated turn -------------------------------
%   psi_dot = g * tan(phi) / Va
%
% This is the block that couples roll to heading. Without it, banking the
% aircraft would do nothing at all.
%
% tan() grows without bound near 90 degrees, but the roll saturation caps
% bank at 35 degrees where tan is a well-behaved 0.7 - so the saturation
% is doing safety work here, not just realism.

add_block('simulink/Math Operations/Trigonometric Function', [mdl '/tan_phi'], ...
    'Operator', 'tan', 'Position', pos(420, 420));

add_block('simulink/Math Operations/Gain', [mdl '/g_gain'], ...
    'Gain', 'cfg.env.g', 'Position', pos(490, 420));

add_block('simulink/Math Operations/Divide', [mdl '/psi_dot'], ...
    'Inputs', '*/', 'Position', pos(560, 420));

add_block('simulink/Continuous/Integrator', [mdl '/int_psi'], ...
    'InitialCondition', 'cfg.mission.psi0', 'Position', pos(630, 420));

add_line(mdl, 'int_phi/1',  'tan_phi/1',  'autorouting', 'on');
add_line(mdl, 'tan_phi/1',  'g_gain/1',   'autorouting', 'on');
add_line(mdl, 'g_gain/1',   'psi_dot/1',  'autorouting', 'on');
add_line(mdl, 'int_Va/1',   'psi_dot/2',  'autorouting', 'on');
add_line(mdl, 'psi_dot/1',  'int_psi/1',  'autorouting', 'on');

fprintf('Phase 3: coordinated turn built\n');

%% ---------- Phase 4: position kinematics ----------------------------
%   pn_dot =  Va * cos(gam) * cos(psi)
%   pe_dot =  Va * cos(gam) * sin(psi)
%   pd_dot = -Va * sin(gam)
%
% Va is how fast; gam and psi are which way. The trig splits one speed
% into three directions. cos(gam) is the fraction going horizontally,
% sin(gam) the fraction going vertically - so the total is always Va.
%
% The -1 gain on Down is the NED convention: climbing means altitude
% increasing, and altitude is -pd, so pd must decrease.

add_block('simulink/Math Operations/Trigonometric Function', [mdl '/cos_gam'], ...
    'Operator', 'cos', 'Position', pos(420, 500));
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/cos_psi'], ...
    'Operator', 'cos', 'Position', pos(420, 560));
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/sin_psi'], ...
    'Operator', 'sin', 'Position', pos(420, 620));
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/sin_gam'], ...
    'Operator', 'sin', 'Position', pos(420, 680));

add_block('simulink/Math Operations/Product', [mdl '/pn_dot'], ...
    'Inputs', '3', 'Position', pos(510, 500));
add_block('simulink/Math Operations/Product', [mdl '/pe_dot'], ...
    'Inputs', '3', 'Position', pos(510, 590));
add_block('simulink/Math Operations/Product', [mdl '/pd_prod'], ...
    'Inputs', '2', 'Position', pos(510, 680));

add_block('simulink/Math Operations/Gain', [mdl '/neg_one'], ...
    'Gain', '-1', 'Position', pos(580, 680));

add_block('simulink/Continuous/Integrator', [mdl '/int_pn'], ...
    'InitialCondition', 'cfg.mission.home(1)', 'Position', pos(650, 500));
add_block('simulink/Continuous/Integrator', [mdl '/int_pe'], ...
    'InitialCondition', 'cfg.mission.home(2)', 'Position', pos(650, 590));
add_block('simulink/Continuous/Integrator', [mdl '/int_pd'], ...
    'InitialCondition', '-cfg.mission.alt0', 'Position', pos(650, 680));

% Trig inputs
add_line(mdl, 'int_gam/1', 'cos_gam/1', 'autorouting', 'on');
add_line(mdl, 'int_psi/1', 'cos_psi/1', 'autorouting', 'on');
add_line(mdl, 'int_psi/1', 'sin_psi/1', 'autorouting', 'on');
add_line(mdl, 'int_gam/1', 'sin_gam/1', 'autorouting', 'on');

% North: Va * cos(gam) * cos(psi)
add_line(mdl, 'int_Va/1',  'pn_dot/1', 'autorouting', 'on');
add_line(mdl, 'cos_gam/1', 'pn_dot/2', 'autorouting', 'on');
add_line(mdl, 'cos_psi/1', 'pn_dot/3', 'autorouting', 'on');
add_line(mdl, 'pn_dot/1',  'int_pn/1', 'autorouting', 'on');

% East: Va * cos(gam) * sin(psi)
add_line(mdl, 'int_Va/1',  'pe_dot/1', 'autorouting', 'on');
add_line(mdl, 'cos_gam/1', 'pe_dot/2', 'autorouting', 'on');
add_line(mdl, 'sin_psi/1', 'pe_dot/3', 'autorouting', 'on');
add_line(mdl, 'pe_dot/1',  'int_pe/1', 'autorouting', 'on');

% Down: -Va * sin(gam)
add_line(mdl, 'int_Va/1',   'pd_prod/1', 'autorouting', 'on');
add_line(mdl, 'sin_gam/1',  'pd_prod/2', 'autorouting', 'on');
add_line(mdl, 'pd_prod/1',  'neg_one/1', 'autorouting', 'on');
add_line(mdl, 'neg_one/1',  'int_pd/1',  'autorouting', 'on');

fprintf('Phase 4: position kinematics built\n');

%% ---------- Phase 5: outports ---------------------------------------
% Order matches ng_state_idx exactly:
%   1 pn, 2 pe, 3 pd, 4 Va, 5 psi, 6 gam, 7 phi
%
% That is not cosmetic. It means the Simulink output vector and the .m
% state vector are the same shape, so Step 2.7 compares them directly
% instead of reordering by hand.

outport(mdl, 'pn',  1, 780, 500, 'int_pn');
outport(mdl, 'pe',  2, 780, 590, 'int_pe');
outport(mdl, 'pd',  3, 780, 680, 'int_pd');
outport(mdl, 'Va',  4, 780, 300, 'int_Va');
outport(mdl, 'psi', 5, 780, 420, 'int_psi');
outport(mdl, 'gam', 6, 780, 180, 'int_gam');
outport(mdl, 'phi', 7, 780, 60,  'int_phi');

fprintf('Phase 5: outports added\n');

%% ---------- Phase 6: save -------------------------------------------
if ~isfolder('models')
    mkdir('models');
end

save_system(mdl, fullfile('models', [mdl '.slx']));

fprintf('\nModel saved to models/%s.slx\n', mdl);
fprintf('Blocks: %d\n', numel(find_system(mdl, 'Type', 'Block')));

end

%% ======================= helper functions ==========================

function lag_channel(mdl, name, portnum, y, gainexpr, satexpr, ic)
% One first-order lag channel: Inport -> Sum -> Gain -> Saturation ->
% Integrator -> feedback.

add_block('simulink/Sources/In1', [mdl '/' name '_cmd'], ...
    'Port', num2str(portnum), 'Position', pos(60, y));

add_block('simulink/Math Operations/Sum', [mdl '/err_' name], ...
    'Inputs', '+-', 'Position', pos(150, y));

add_block('simulink/Math Operations/Gain', [mdl '/k_' name], ...
    'Gain', gainexpr, 'Position', pos(220, y));

add_block('simulink/Discontinuities/Saturation', [mdl '/sat_' name], ...
    'UpperLimit', satexpr, 'LowerLimit', ['-' satexpr], 'Position', pos(290, y));

add_block('simulink/Continuous/Integrator', [mdl '/int_' name], ...
    'InitialCondition', ic, 'Position', pos(360, y));

add_line(mdl, [name '_cmd/1'], ['err_' name '/1'], 'autorouting', 'on');
add_line(mdl, ['err_' name '/1'], ['k_' name '/1'], 'autorouting', 'on');
add_line(mdl, ['k_' name '/1'], ['sat_' name '/1'], 'autorouting', 'on');
add_line(mdl, ['sat_' name '/1'], ['int_' name '/1'], 'autorouting', 'on');

% The feedback wire is what makes it a lag: as the state approaches the
% command the error shrinks, so the rate drops. Fast when far, slow when
% close.
add_line(mdl, ['int_' name '/1'], ['err_' name '/2'], 'autorouting', 'on');

end

% ------------------------------------------------------------------------
function outport(mdl, name, portnum, x, y, src)

add_block('simulink/Sinks/Out1', [mdl '/' name], ...
    'Port', num2str(portnum), 'Position', pos(x, y));

add_line(mdl, [src '/1'], [name '/1'], 'autorouting', 'on');

end

% ------------------------------------------------------------------------
function p = pos(x, y)
% Standard block rectangle: [left top right bottom].

p = [x, y, x+40, y+30];

end