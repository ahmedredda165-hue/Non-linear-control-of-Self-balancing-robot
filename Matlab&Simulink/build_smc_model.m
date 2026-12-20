function build_smc_model()
%BUILD_SMC_MODEL  Creates robot_smc.slx: sliding mode control on the NONLINEAR plant.
%
%  x_d ─►┌──────────────┐ T_cmd ┌────────┐ T ┌──────────────────┐ dX ┌─────┐ X
%        │ SMC          ├──────►│Sat Tmax├──►│ Nonlinear Plant   ├───►│ 1/s ├──┬──►
%  X ───►│ smc_control  ├─► s   └────────┘   │ robot_dynamics    │    └─────┘  │
%  ▲     └──────────────┘                Fd ►│ (true params p)   │◄────────────┤
%  └──────────────────────────────────────────────────────────────────────────┘

mdl = 'robot_smc';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end

smc_init;                                   % variables needed while building
vars = {'p','pn','Cs','Ksm','phi','use_sign','Tmax','X0','x_step','t_xstep', ...
        'Fd_amp','t_Fd','t_stop','th_max'};
for k = 1:numel(vars), assignin('base', vars{k}, eval(vars{k})); end

new_system(mdl);
open_system(mdl);
% fixed-step solver: sign(s) chattering would stall a variable-step solver
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '1e-4', ...
               'StopTime', 't_stop', 'InitFcn', 'smc_init;');

blk = @(lib, name, varargin) add_block(lib, [mdl '/' name], varargin{:});
L   = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');

% ---------------- sources ----------------
blk('simulink/Sources/Step', 'x_d', 'Time', 't_xstep', 'Before', '0', 'After', 'x_step', ...
    'Position', [30 60 60 90]);
blk('simulink/Sources/Step', 'Fd', 'Time', 't_Fd', 'Before', '0', 'After', 'Fd_amp', ...
    'Position', [380 190 410 220]);

% ---------------- SMC controller ----------------
blk('simulink/User-Defined Functions/MATLAB Function', 'SMC controller', ...
    'Position', [120 50 260 150]);
setMatlabFcn([mdl '/SMC controller'], ...
    sprintf(['function [T, s] = smc(X, x_d, z, Cs, Ksm, phi, use_sign, pn)\n' ...
             '%%#codegen\n' ...
             '[T, s] = smc_control(X, x_d, z, Cs, Ksm, phi, use_sign, pn);\n']), ...
    {'Cs','Ksm','phi','use_sign','pn'});

% integral of the position error  z = int(x - x_d) dt
blk('simulink/Math Operations/Sum', 'e_x', 'Inputs', '|+-', 'IconShape', 'round', ...
    'Position', [40 175 60 195]);
blk('simulink/Continuous/Integrator', 'z = int(x - x_d)', 'Position', [80 170 110 200]);

blk('simulink/Discontinuities/Saturation', 'Torque limit', ...
    'UpperLimit', 'Tmax', 'LowerLimit', '-Tmax', 'Position', [310 55 350 85]);

% ---------------- nonlinear plant ----------------
blk('simulink/User-Defined Functions/MATLAB Function', 'Nonlinear Plant', ...
    'Position', [450 50 590 170]);
setMatlabFcn([mdl '/Nonlinear Plant'], ...
    sprintf(['function dX = plant(X, T, Fd, p)\n' ...
             '%%#codegen\n' ...
             'dX = robot_dynamics(X, T, Fd, p);\n']), {'p'});
blk('simulink/Continuous/Integrator', 'Integrator', 'InitialCondition', 'X0', ...
    'Position', [640 95 670 125]);
blk('simulink/Signal Routing/Demux', 'Demux X', 'Outputs', '4', 'Position', [720 70 725 150]);

% ---------------- scopes / logs / stop ----------------
blk('simulink/Math Operations/Gain', 'rad2deg', 'Gain', '180/pi', 'Position', [790 20 830 50]);
blk('simulink/Sinks/Scope', 'theta [deg]', 'Position', [870 20 900 50]);
blk('simulink/Signal Routing/Mux', 'Mux x', 'Inputs', '2', 'Position', [790 190 795 230]);
blk('simulink/Sinks/Scope', 'x & x_d [m]', 'Position', [870 195 900 225]);
blk('simulink/Sinks/Scope', 'Torque T [Nm]', 'Position', [400 5 430 35]);
blk('simulink/Sinks/Scope', 'sliding variable s', 'Position', [310 130 340 160]);

blk('simulink/Sinks/To Workspace', 'log X',  'VariableName', 'X_log',  'SaveFormat', 'Timeseries', 'Position', [720 260 780 280]);
blk('simulink/Sinks/To Workspace', 'log T',  'VariableName', 'T_log',  'SaveFormat', 'Timeseries', 'Position', [400 100 460 120]);
blk('simulink/Sinks/To Workspace', 'log s',  'VariableName', 's_log',  'SaveFormat', 'Timeseries', 'Position', [310 180 370 200]);
blk('simulink/Sinks/To Workspace', 'log xd', 'VariableName', 'xd_log', 'SaveFormat', 'Timeseries', 'Position', [120 5 180 25]);

blk('simulink/Math Operations/Abs', 'Abs', 'Position', [790 100 820 130]);
blk('simulink/Logic and Bit Operations/Compare To Constant', 'fallen?', ...
    'relop', '>=', 'const', 'th_max', 'Position', [850 95 910 135]);
blk('simulink/Sinks/Stop Simulation', 'Stop', 'Position', [940 100 970 130]);
for k = [2 4]
    blk('simulink/Sinks/Terminator', sprintf('Term%d', k), 'Position', [760 60+20*k 770 70+20*k]);
end

% ---------------- wiring ----------------
L('Integrator/1',       'SMC controller/1');     % X
L('x_d/1',              'SMC controller/2');     % x_d
L('Demux X/1',          'e_x/1');                % + x
L('x_d/1',              'e_x/2');                % - x_d
L('e_x/1',              'z = int(x - x_d)/1');
L('z = int(x - x_d)/1', 'SMC controller/3');     % z
L('SMC controller/1',   'Torque limit/1');       % T
L('Torque limit/1',     'Nonlinear Plant/2');
L('Fd/1',               'Nonlinear Plant/3');
L('Integrator/1',       'Nonlinear Plant/1');
L('Nonlinear Plant/1',  'Integrator/1');
L('Integrator/1',       'Demux X/1');

L('Demux X/3',          'rad2deg/1');
L('rad2deg/1',          'theta [deg]/1');
L('Demux X/1',          'Mux x/1');
L('x_d/1',              'Mux x/2');
L('Mux x/1',            'x & x_d [m]/1');
L('Torque limit/1',     'Torque T [Nm]/1');
L('SMC controller/2',   'sliding variable s/1');
L('Demux X/3',          'Abs/1');
L('Abs/1',              'fallen?/1');
L('fallen?/1',          'Stop/1');
L('Demux X/2',          'Term2/1');
L('Demux X/4',          'Term4/1');

L('Integrator/1',       'log X/1');
L('Torque limit/1',     'log T/1');
L('SMC controller/2',   'log s/1');
L('x_d/1',              'log xd/1');

save_system(mdl);
fprintf('Built %s.slx\n', mdl);
end

function setMatlabFcn(path, code, params)
% Put code into a MATLAB Function block and mark workspace parameters.
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', path);
ch.Script = code;
for k = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
end
