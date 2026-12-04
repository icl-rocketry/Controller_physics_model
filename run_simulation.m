function results = run_simulation(opts)
% RUN_SIMULATION  Closed-loop landing run: the Simulink plant with basic_controller.
%   results = run_simulation()                      batch run, then a summary and plots
%   results = run_simulation(view = "live")         watch while it computes (paced to real time)
%   results = run_simulation(view = "replay")       batch run, then play it back at real-time speed
%   results = run_simulation(backend = "matlab")    same run through main_loop/Run_sim (cross-check)
%   results = run_simulation(scenario = "nominal")  vertical start, no wind (default "perturbed")
% Other options: Ts (controller period, 0.02 s), log_dt (logging interval, 0.01 s), speed
% (pacing and replay rate, 1 = real time), rebuild (true rebuilds closed_loop.slx), plot (false: no figures).
%
% results: t (N x 1), x (N x 14), x_add (N x 20), Pc (N x 1, Pa), thrust (N x 1, N), u (N x 6),
% relight_cmd (N x 1), phase (MATLAB backend only), backend. Simulink fills x_add and Pc,
% the MATLAB loop fills phase.
    arguments
        opts.view (1,1) string {mustBeMember(opts.view, ["none", "live", "replay"])} = "none"
        opts.backend (1,1) string {mustBeMember(opts.backend, ["simulink", "matlab"])} = "simulink"
        opts.scenario (1,1) string {mustBeMember(opts.scenario, ["nominal", "perturbed"])} = "perturbed"
        opts.Ts (1,1) double {mustBePositive} = 0.02
        opts.log_dt (1,1) double {mustBePositive} = 0.01
        opts.speed (1,1) double {mustBePositive} = 1
        opts.rebuild (1,1) logical = false
        opts.plot (1,1) logical = true
    end
    if isempty(which('make_config'))
        run(fullfile(fileparts(mfilename('fullpath')), 'startup.m'));
    end
    config = make_config();
    config = apply_scenario(config, opts.scenario);
    preflight(config, opts);

    if opts.backend == "simulink"
        results = run_simulink(config, opts);
    else
        clear basic_controller             % reset its persistent integrator and ignition latch
        results = run_matlab(config, opts);
    end
    summarise(results, config);
    if opts.plot
        plot_results(results);
    end
    if opts.view == "replay" || (opts.view == "live" && opts.backend == "matlab")
        replay(results, config, opts.speed);
    end
end

% ---------------------------------------------------------------------------------------------
function config = apply_scenario(config, scenario)
% "perturbed": 5 deg tilt about inertial y, body rates [1; 0.2; 0] rad/s and a 5 m/s wind along x,
% so that the gimbal and the fins have something to do. "nominal" keeps make_config's state.
    if scenario == "perturbed"
        th = deg2rad(5);
        config.x0(7:10) = quat_mul([0; sin(th / 2); 0; cos(th / 2)], config.x0(7:10));
        config.x0(11:13) = [1; 0.2; 0];
        config.wind_I = [5; 0; 0];
    end
end

function q = quat_mul(a, b)
% Hamilton product, scalar last: quat_to_R_BI(quat_mul(a, b)) = quat_to_R_BI(a) * quat_to_R_BI(b)
    q = [a(4) * b(1:3) + b(4) * a(1:3) + cross(a(1:3), b(1:3)); a(4) * b(4) - a(1:3)' * b(1:3)];
end

function preflight(config, opts)
% Stops before a long run on the faults that would otherwise fail silently (zero thrust, an
% immediate flame-out) and on settings Simulink would reject.
    assert(config.max_Pc > 1e5, ['config.max_Pc = %g: thrust_sweep.csv stores P_c in bar. ' ...
        'Convert it in LoadEngineTables: sweep.P_c = 1e5 * sweep.P_c;'], config.max_Pc);
    assert(nargin('throttle2angle') == 3, 'throttle2angle must take (u, P_amb, config).');
    for T = [opts.Ts, opts.log_dt]
        assert(abs(T / config.dt - round(T / config.dt)) < 1e-9, ...
            'Ts and log_dt must be whole multiples of config.dt (%g s).', config.dt);
    end
    % relight hand-over: where is the valve when phase 2 first reports 'lit'?
    v = [config.alpha_closed; 0];  t = 0;  lit = false;
    while ~lit && t < 2
        [~, ~, ~, ~, ~, v_dot, lit] = Engine_dynamics_fn(0, 0, 0, config.r_dry, config.r_engine, v, ...
            2, t, true, 101325, config);
        v = v + config.dt * v_dot;  t = t + config.dt;
    end
    assert(lit, 'The relight model never reports the engine lit (2 s of phase 2 at sea level).');
    assert(v(1) >= config.min_alpha_fuel, ['The relight hands over at t = %.3f s with the valve at ' ...
        '%.1f deg, below the mapped range (%.1f deg): phase 3 would read that as a flame-out and the ' ...
        'engine could not relight. Hand over only once the valve is in range (Engine_dynamics_fn, phase 2).'], ...
        t, v(1), config.min_alpha_fuel);
end

% ---------------------------------------------------------------------------------------------
function results = run_simulink(config, opts)
    mdl = 'closed_loop';
    configure_plant(config);
    if opts.rebuild || isempty(which([mdl '.slx']))
        build_closed_loop(opts.Ts);
    end
    load_system(mdl);
    mf = get_param([mdl '/Controller'], 'MATLABFunctionConfiguration');
    if str2double(mf.SampleTime) ~= opts.Ts
        mf.SampleTime = num2str(opts.Ts);
    end
    live = opts.view == "live";
    set_param([mdl '/Live view'], 'Commented', char(matlab.lang.OnOffSwitchState(~live)));

    % The models read 'config' and 'log_dt' by name. The base-workspace copies let closed_loop.slx
    % also be run from the Simulink editor after this; the SimulationInput values apply to this run.
    assignin('base', 'config', config);
    assignin('base', 'log_dt', opts.log_dt);
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('config', config);
    in = in.setVariable('log_dt', opts.log_dt);
    if live
        in = in.setModelParameter('EnablePacing', 'on', 'PacingRate', num2str(opts.speed));
        live_view(config);
    end
    tic;
    out = sim(in);
    if ~isempty(out.ErrorMessage)
        error('Simulation failed: %s', out.ErrorMessage);
    end
    fprintf('Simulink run: %.1f s of flight in %.1f s\n', out.x.Time(end), toc);

    [t, X] = ts2mat(out.x);
    [~, XA] = ts2mat(out.x_add);
    [~, Pc] = ts2mat(out.Pc);
    [tu, U] = ts2mat(out.u);
    [~, RC] = ts2mat(out.relight_cmd);
    thrust = zeros(size(t));
    for k = 1:numel(t)
        [~, ~, P_amb] = standard_atm_function(X(k, 3), config.h_pad);
        thrust(k) = nozzle_thrust(Pc(k), P_amb, config);
    end
    results = struct('t', t, 'x', X, 'x_add', XA, 'Pc', Pc, 'thrust', thrust, ...
        'u', interp1(tu, U, t, 'previous', 'extrap'), ...
        'relight_cmd', interp1(tu, RC, t, 'previous', 'extrap'), 'phase', [], 'backend', "simulink");
end

function configure_plant(config)
% Settings the plant models need, applied and saved only where they differ (and reported):
% fixed-step ode4 at config.dt in all three models (referenced models must match the top
% model's solver), and the integrators' initial conditions (zero gives a zero quaternion).
    for m = ["physics_model", "dynamics", "Engine_Model"]
        m = char(m);
        load_system(m);
        changed = {};
        if ~strcmp(get_param(m, 'SolverType'), 'Fixed-step') || ~strcmp(get_param(m, 'Solver'), 'ode4') ...
                || ~strcmp(get_param(m, 'FixedStep'), 'config.dt')
            set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'config.dt');
            changed{end + 1} = 'solver: fixed-step ode4 at config.dt'; %#ok<AGROW>
        end
        if strcmp(m, 'physics_model')
            ports = {'x', 'config.x0'; 'x_add', 'config.x_add0'};
            for k = 1:2
                pc = get_param([m '/' ports{k, 1}], 'PortConnectivity');
                src = pc(1).SrcBlock;                        % the integrator feeding this outport
                assert(strcmp(get_param(src, 'BlockType'), 'Integrator'), ...
                    'Expected an Integrator to drive outport %s of physics_model.', ports{k, 1});
                if ~strcmp(get_param(src, 'InitialCondition'), ports{k, 2})
                    set_param(src, 'InitialCondition', ports{k, 2});
                    changed{end + 1} = sprintf('%s initial condition = %s', get_param(src, 'Name'), ports{k, 2}); %#ok<AGROW>
                end
            end
        end
        if ~isempty(changed)
            save_system(m);
            fprintf('%s: set %s (saved)\n', m, strjoin(changed, '; '));
        end
    end
end

function [t, X] = ts2mat(ts)
% timeseries -> time column and one row per sample (column signals log as n x 1 x N)
    t = ts.Time;
    X = ts.Data;
    if ndims(X) == 3
        X = reshape(permute(X, [3 1 2]), size(X, 3), []);
    end
end

% ---------------------------------------------------------------------------------------------
function results = run_matlab(config, opts)
% Same scenario through main_loop/Run_sim, with the controller sampled every Ts and held in
% between, as the discrete block in closed_loop.slx does.
    t_next = 0;  u_hold = zeros(6, 1);  r_hold = 0;  ulog = zeros(0, 8);
    tic;
    [X, t, phase] = Run_sim(config.x0, config.x_add0, 0, config, @held);
    fprintf('MATLAB run: %.1f s of flight in %.1f s\n', t(end), toc);
    U = interp1(ulog(:, 1), ulog(:, 2:7), t, 'previous', 'extrap');
    % thrust is not returned by Run_sim: steady-state value of the command while running
    thrust = (phase == 3) .* U(:, 1) * config.throttle_scale;
    results = struct('t', t, 'x', X, 'x_add', [], 'Pc', [], 'thrust', thrust, 'u', U, ...
        'relight_cmd', interp1(ulog(:, 1), ulog(:, 8), t, 'previous', 'extrap'), ...
        'phase', phase, 'backend', "matlab");

    function [u, relight_cmd] = held(t, x, ~)
        if t >= t_next - 1e-9
            [u_hold, r_hold] = basic_controller(t, x, config);
            t_next = t_next + opts.Ts;
            ulog(end + 1, :) = [t, u_hold', r_hold];
        end
        u = u_hold;
        relight_cmd = r_hold;
    end
end

% ---------------------------------------------------------------------------------------------
function summarise(r, config)
    tilt = tilt_deg(r.x);
    k_cmd = find(r.relight_cmd > 0, 1);
    fprintf('\n%s backend, %.2f s simulated\n', r.backend, r.t(end));
    if isempty(k_cmd)
        fprintf('  no relight command\n');
    else
        fprintf('  relight command  t = %.2f s, h = %.0f m, v_z = %.1f m/s\n', ...
            r.t(k_cmd), r.x(k_cmd, 3), r.x(k_cmd, 6));
    end
    on = r.thrust > 0;
    k_on = find(on, 1);
    if ~isempty(k_on)
        fprintf('  engine producing thrust from t = %.2f s\n', r.t(k_on));
        k_off = find(~on(k_on:end), 1) + k_on - 1;
        if ~isempty(k_off) && r.x(k_off, 3) > 0.5
            fprintf('  ENGINE OUT at t = %.2f s, h = %.0f m (flame-out: throttle below the map, or propellant)\n', ...
                r.t(k_off), r.x(k_off, 3));
        end
    end
    v = r.x(end, 4:6);
    fprintf('  end              t = %.2f s, h = %.2f m, v = [%.2f %.2f %.2f] m/s, tilt %.1f deg, %.1f m from the pad\n', ...
        r.t(end), r.x(end, 3), v, tilt(end), hypot(r.x(end, 1), r.x(end, 2)));
    fprintf('  propellant used  %.2f of %.2f kg\n', r.x(1, 14) - r.x(end, 14), config.m_fuel0 + config.m_ox0);
    if ~isempty(r.x_add) && any(diff(r.x_add(:, 17)) > 1e-9)
        warning(['The fuel mass x_add(17) increases: the tank derivatives have the wrong sign ' ...
            '(dynamics.slx, Mux inputs 3 and 4).']);
    end
end

function tilt = tilt_deg(X)
% angle between the nose and the inertial vertical, per row of X
    tilt = zeros(size(X, 1), 1);
    for k = 1:size(X, 1)
        R = quat_to_R_BI(X(k, 7:10)');
        tilt(k) = acosd(min(max(R(3, 1), -1), 1));
    end
end

function plot_results(r)
    t = r.t;  X = r.x;  U = r.u;
    f = figure('Name', sprintf('Landing run (%s)', r.backend), 'NumberTitle', 'off', 'Color', 'w', ...
        'Position', [60 60 1400 850]);
    tl = tiledlayout(f, 3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    k_ign = find(r.relight_cmd > 0, 1);

    ax = nexttile(tl);
    plot3(ax, X(:, 1), X(:, 2), X(:, 3), 'LineWidth', 1.5);  hold(ax, 'on');  grid(ax, 'on');
    if ~isempty(k_ign)
        plot3(ax, X(k_ign, 1), X(k_ign, 2), X(k_ign, 3), 'o', 'MarkerFaceColor', [0.95 0.45 0]);
    end
    plot3(ax, X(end, 1), X(end, 2), X(end, 3), 'kv', 'MarkerFaceColor', 'k');
    xlabel(ax, 'x (m)');  ylabel(ax, 'y (m)');  zlabel(ax, 'z (m)');  title(ax, 'Trajectory (o relight, v end)');

    ax = nexttile(tl);
    plot(ax, t, X(:, 3), 'LineWidth', 1.5);  grid(ax, 'on');  mark(ax, t, k_ign);
    xlabel(ax, 't (s)');  ylabel(ax, 'altitude (m)');  title(ax, 'Altitude');

    ax = nexttile(tl);
    plot(ax, t, X(:, 4:6), 'LineWidth', 1.2);  grid(ax, 'on');  mark(ax, t, k_ign);
    legend(ax, 'v_x', 'v_y', 'v_z', 'Location', 'best');  xlabel(ax, 't (s)');  ylabel(ax, 'm/s');
    title(ax, 'Velocity (inertial)');

    ax = nexttile(tl);
    plot(ax, t, tilt_deg(X), 'LineWidth', 1.5);  grid(ax, 'on');  mark(ax, t, k_ign);
    xlabel(ax, 't (s)');  ylabel(ax, 'deg');  title(ax, 'Tilt from vertical');

    ax = nexttile(tl);
    plot(ax, t, X(:, 11:13), 'LineWidth', 1.2);  grid(ax, 'on');  mark(ax, t, k_ign);
    legend(ax, 'p', 'q', 'r', 'Location', 'best');  xlabel(ax, 't (s)');  ylabel(ax, 'rad/s');
    title(ax, 'Body rates');

    ax = nexttile(tl);
    yyaxis(ax, 'left');   plot(ax, t, U(:, 1), 'LineWidth', 1.2);  ylabel(ax, 'throttle command');
    yyaxis(ax, 'right');  plot(ax, t, r.thrust, 'LineWidth', 1.2);  ylabel(ax, 'thrust (N)');
    grid(ax, 'on');  xlabel(ax, 't (s)');  title(ax, 'Throttle and thrust');

    ax = nexttile(tl);
    yyaxis(ax, 'left');
    if isempty(r.Pc)
        stairs(ax, t, r.phase, 'LineWidth', 1.2);  ylabel(ax, 'engine phase');  ylim(ax, [0.5 3.5]);
    else
        plot(ax, t, r.Pc / 1e5, 'LineWidth', 1.2);  ylabel(ax, 'P_c (bar)');
    end
    yyaxis(ax, 'right');  plot(ax, t, X(:, 14), 'LineWidth', 1.2);  ylabel(ax, 'mass (kg)');
    grid(ax, 'on');  xlabel(ax, 't (s)');  title(ax, 'Engine and mass');

    ax = nexttile(tl);
    plot(ax, t, rad2deg(U(:, 2:3)), '--', 'LineWidth', 1);  hold(ax, 'on');
    names = {'y cmd', 'z cmd'};
    if ~isempty(r.x_add)                   % actual angles are logged by Simulink only
        ax.ColorOrderIndex = 1;
        plot(ax, t, rad2deg(r.x_add(:, [13 15])), 'LineWidth', 1.5);
        names = [names, {'y', 'z'}];
    end
    grid(ax, 'on');  legend(ax, names, 'Location', 'best');
    xlabel(ax, 't (s)');  ylabel(ax, 'deg');  title(ax, 'Gimbal (dashed: command)');

    ax = nexttile(tl);
    plot(ax, t, rad2deg(U(:, 4)), 'k--', 'LineWidth', 1);  hold(ax, 'on');
    names = {'command'};
    if ~isempty(r.x_add)
        plot(ax, t, rad2deg(r.x_add(:, [3 7 11])), 'LineWidth', 1.2);
        names = [names, {'fin 1', 'fin 2', 'fin 3'}];
    end
    grid(ax, 'on');  legend(ax, names, 'Location', 'best');
    xlabel(ax, 't (s)');  ylabel(ax, 'deg');  title(ax, 'Grid fins');
end

function mark(ax, t, k)
    if ~isempty(k)
        xline(ax, t(k), ':', 'relight');
    end
end

function replay(r, config, speed)
% Plays the logged run in live_view, 'speed' times faster than real time.
    live_view(config);
    if isempty(r.x_add)
        gimbal = r.u(:, 2:3);              % MATLAB backend: commanded angles (actual not logged)
    else
        gimbal = r.x_add(:, [13 15]);
    end
    t0 = tic;
    k = 1;
    while k < numel(r.t)
        k = max(k, find(r.t <= toc(t0) * speed, 1, 'last'));
        if ~live_view(r.t(k), r.x(k, :)', gimbal(k, :)', r.thrust(k))
            break                          % window closed
        end
        pause(0.01);
    end
end
