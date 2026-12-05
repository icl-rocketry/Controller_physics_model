function build_closed_loop(Ts, Ts_view)
% BUILD_CLOSED_LOOP  Creates Simulink/closed_loop.slx: the plant (physics_model, by model
% reference) in a loop with basic_controller, a touchdown stop, logging and a live view.
%   build_closed_loop(Ts, Ts_view)
%   Ts       controller sample time (s), default 0.02
%   Ts_view  live-view frame interval (s), default 0.05
% The plant is not modified. run_simulation builds this model when it is missing.
%
%   Clock ----------------> Controller (discrete, Ts) --u, relight_cmd--> Plant (physics_model)
%   Plant x --------------> Controller                                     |
%   Plant x --------------> Touchdown -> Stop Simulation                   |
%   Plant x, x_add, Pc ---> To Workspace (x, x_add, Pc at log_dt), u and relight_cmd at Ts
%   Clock, x, x_add, Pc --> Live view (extrinsic plotting, commented out unless asked for)
    arguments
        Ts (1,1) double {mustBePositive} = 0.02
        Ts_view (1,1) double {mustBePositive} = 0.05
    end
    mdl = 'closed_loop';
    folder = fileparts(which('physics_model'));
    target = fullfile(folder, [mdl '.slx']);
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if isfile(target)
        delete(target); % rebuilt below; a copy left on the path makes new_system warn of shadowing
    end
    new_system(mdl);

    add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [40 80 70 110]);
    add_block('simulink/Ports & Subsystems/Model', [mdl '/Plant'], 'ModelName', 'physics_model', ...
        'SimulationMode', 'Normal', 'Position', [420 70 580 190]);
    add_mfunction(mdl, 'Controller', ...
        {'function [u, relight_cmd] = controller(t, x, config)'
         '% Runs every Ts; the plant sees the outputs held between samples.'
         '    [u, relight_cmd] = basic_controller(t, x, config);'
         'end'}, Ts, [180 70 320 150], {'u', '[6 1]'; 'relight_cmd', '1'});
    add_mfunction(mdl, 'Touchdown', ...
        {'function stop = touchdown(x)'
         '    stop = x(3) <= 0;'
         'end'}, 0, [680 230 780 270]);
    add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], 'Position', [830 235 860 265]);
    add_mfunction(mdl, 'Live view', ...
        {'function live(t, x, x_add, Pc, config)'
         '% Draws a frame in MATLAB (extrinsic call). Normal simulation mode only.'
         '    coder.extrinsic(''live_view'');'
         '    [~, ~, P_amb] = standard_atm_function(x(3), config.h_pad);'
         '    live_view(t, x, x_add([13; 15]), nozzle_thrust(Pc, P_amb, config));'
         'end'}, Ts_view, [680 320 800 420]);
    set_param([mdl '/Live view'], 'Commented', 'on');

    names = {'x', 'x_add', 'Pc', 'u', 'relight_cmd'};
    rates = {'log_dt', 'log_dt', 'log_dt', '-1', '-1'};      % u and relight_cmd log at Ts
    for k = 1:numel(names)
        add_block('simulink/Sinks/To Workspace', [mdl '/log ' names{k}], 'VariableName', names{k}, ...
            'SaveFormat', 'Timeseries', 'SampleTime', rates{k}, ...
            'Position', [880 40 + 50 * (k - 1) 960 70 + 50 * (k - 1)]);
    end

    lines = {'Clock/1', 'Controller/1';   'Plant/1', 'Controller/2';
             'Controller/1', 'Plant/1';   'Controller/2', 'Plant/2';
             'Plant/1', 'Touchdown/1';    'Touchdown/1', 'Stop/1';
             'Clock/1', 'Live view/1';    'Plant/1', 'Live view/2';
             'Plant/2', 'Live view/3';    'Plant/3', 'Live view/4';
             'Plant/1', 'log x/1';        'Plant/2', 'log x_add/1';
             'Plant/3', 'log Pc/1';       'Controller/1', 'log u/1';
             'Controller/2', 'log relight_cmd/1'};
    for k = 1:size(lines, 1)
        add_line(mdl, lines{k, 1}, lines{k, 2}, 'autorouting', 'on');
    end

    % Fixed-step RK4 at config.dt, as main_loop/dynamics_step (the referenced models must match:
    % run_simulation checks them). StopTime is a ceiling: the Touchdown block ends the run.
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'config.dt', ...
        'StopTime', 'config.T');
    save_system(mdl, target);
    fprintf('Saved %s\n', target);
end

function add_mfunction(mdl, name, code, Ts, pos, out_sizes)
% MATLAB Function block from code lines. 'config' becomes a parameter (resolved from the
% workspace, as in the plant's blocks). Ts > 0 makes the block discrete with that sample time.
% out_sizes (optional): {output name, size} rows. A block in a feedback loop needs its output
% sizes stated, because Simulink cannot infer them from the code before it knows the inputs.
    if nargin < 6
        out_sizes = cell(0, 2);
    end
    blk = [mdl '/' name];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
    mf = get_param(blk, 'MATLABFunctionConfiguration');
    mf.FunctionScript = strjoin(code, newline);
    if Ts > 0
        mf.UpdateMethod = 'Discrete';
        mf.SampleTime = num2str(Ts);
    end
    rt = sfroot;
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
    p = chart.find('-isa', 'Stateflow.Data', 'Name', 'config');
    if ~isempty(p)
        p.Scope = 'Parameter';
        p.Tunable = false;
    end
    for k = 1:size(out_sizes, 1)
        d = chart.find('-isa', 'Stateflow.Data', 'Name', out_sizes{k, 1});
        d.Props.Array.Size = out_sizes{k, 2};
    end
end
