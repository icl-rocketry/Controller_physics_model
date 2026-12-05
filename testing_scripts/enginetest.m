function enginetest()
% ENGINETEST  Interactive check of the engine model, laid out like gridfintest.
%   Left:   sliders, and a readout of the steady state at the chosen throttle and altitude.
%   Middle: relight, hand-over to the running engine, then a throttle step. These are simulated
%           with the simulation's own functions in Run_sim's order (Engine_dynamics_fn for 'lit',
%           engine_phase_logic, then Engine_dynamics_fn for the valve rates).
%   Right:  the thrust map against the raw thrust_sweep.csv rows (accuracy), and the throttle
%           command against the thrust the engine delivers at this altitude.
% Dragging a slider updates the readout and the right-hand graphs. Releasing it reruns the
% transient (about a second). The valve sliders and the check box change a local copy of
% config only.

    config = make_config();
    assert(nargin('throttle2angle') == 3, ...
        'throttle2angle must take (u, P_amb, config): apply that fix (code review, Part 2) first.');
    assert(config.max_Pc > 1e3, ['config.max_Pc is %.3g: thrust_sweep.csv stores P_c in bar. ' ...
        'Convert it in LoadEngineTables (sweep.P_c = 1e5 * sweep.P_c) first.'], config.max_Pc);
    sweep = sortrows(readtable("thrust_sweep.csv"), "alpha_fuel");
    Pc_raw = sweep.P_c;
    if max(Pc_raw) < 1e3                      % the CSV stores bar
        Pc_raw = 1e5 * Pc_raw;
    end
    [~, ~, P_pad] = standard_atm_function(0, config.h_pad);

    % what the table's thrust column is: one efficiency times nozzle_thrust at the pad pressure
    F_model = arrayfun(@(p) nozzle_thrust(p, P_pad, config), Pc_raw);
    eta_fit = (sweep.thrust' * F_model) / (F_model' * F_model);
    rms_fit = sqrt(mean((sweep.thrust - eta_fit * F_model).^2));

    % characteristic velocity of the steady map and of the relight curve (they should agree)
    cstar_map = median(Pc_raw .* config.A_t ./ sweep.mdot);
    t_end = config.relight_t_end;
        cstar_rl = pp_eval(config.relight_Pc_data, t_end) * config.A_t / ...
        (pp_eval(config.relight_mdot_ox_data, t_end) + pp_eval(config.relight_mdot_fuel_data, t_end));

    % is the hand-over gate already in Engine_dynamics_fn? (closed valve at the end of the relight)
    [~, ~, ~, ~, ~, ~, lit_closed] = Engine_dynamics_fn(0, 0, 0, config.r_dry, config.r_engine, ...
        [config.alpha_closed; 0], 2, t_end, true, P_pad, config);
    gate_in_code = ~lit_closed;

    % sliders: name, unit, min, max, initial value, label format
    spec = {'Throttle',                 '',        0,    1.2, 0.15,                      '%.3f'
            'Altitude above pad',       'm',       0,   3000, 0,                         '%.0f'
            'Throttle after step',      '',        0,    1.2, 0.5,                       '%.3f'
            'Step time',                's',     0.3,    1.5, 0.8,                       '%.2f'
            'Valve natural frequency',  'rad/s',   5,    200, config.valve_angular_vel,  '%.0f'
            'Valve damping ratio',      '',      0.2,      2, config.valve_damping,      '%.2f'
            'Valve slew limit',         'deg/s',  20,   2000, config.max_slew_rate,      '%.0f'};

    f = figure('Name', 'Engine model', 'NumberTitle', 'off', 'Color', 'w', 'Position', [40 40 1500 820]);
    axV = axes('Parent', f, 'Position', [0.28 0.71 0.40 0.24]);   % valve angle
    axP = axes('Parent', f, 'Position', [0.28 0.39 0.40 0.24]);   % chamber pressure and thrust
    axF = axes('Parent', f, 'Position', [0.28 0.07 0.40 0.24]);   % phase and propellant flow
    axT = axes('Parent', f, 'Position', [0.74 0.55 0.24 0.38]);   % thrust map against the data
    axU = axes('Parent', f, 'Position', [0.74 0.07 0.24 0.38]);   % throttle against thrust
    tr = '';                                                      % transient summary for the readout

    % controls (as gridfintest), plus the hand-over gate
    n = size(spec, 1);
    lbl = gobjects(n, 1);  sld = gobjects(n, 1);
    for i = 1:n
        yp = 780 - 46 * i;
        lbl(i) = uicontrol(f, 'Style', 'text', 'Position', [20 yp+20 300 18], ...
            'HorizontalAlignment', 'left', 'BackgroundColor', 'w');
        sld(i) = uicontrol(f, 'Style', 'slider', 'Position', [20 yp 300 20], 'Min', spec{i,3}, ...
            'Max', spec{i,4}, 'Value', min(max(spec{i,5}, spec{i,3}), spec{i,4}), ...
            'Callback', @(~, ~) redraw(true));
        addlistener(sld(i), 'ContinuousValueChange', @(~, ~) redraw(false));
    end
    gate = uicontrol(f, 'Style', 'checkbox', 'Position', [20 780 - 46 * (n + 1) + 16 340 20], ...
        'String', 'Hand over only once the valve is inside the map', 'BackgroundColor', 'w', ...
        'Value', double(gate_in_code), 'Callback', @(~, ~) redraw(true));
    if gate_in_code
        set(gate, 'Enable', 'off', 'String', 'Hand-over gate: already in Engine_dynamics_fn');
    end
    out = uicontrol(f, 'Style', 'text', 'Position', [20 8 345 395], 'HorizontalAlignment', 'left', ...
        'FontName', 'FixedWidth', 'FontSize', 8, 'BackgroundColor', 'w');
    redraw(true);

    function redraw(full)
        v = [sld.Value];
        for j = 1:n
            lbl(j).String = sprintf(['%s: ' spec{j,6} ' %s'], spec{j,1}, v(j), spec{j,2});
        end
        u = v(1);  h = v(2);
        [~, ~, P_amb] = standard_atm_function(h, config.h_pad);
        if full
            transient(u, v(3), v(4), P_amb, v(5), v(6), v(7));   % sets tr
        end

        % steady state through the simulation's own chain: throttle -> valve -> map -> thrust
        T_cmd = throttle2thrust(u, config);
        [a_fuel, a_ox] = throttle2angle(u, P_amb, config);
        [T_table, Pc, mf, mo, lit] = angle2data(a_fuel, config);
        F = nozzle_thrust(Pc, P_amb, config);
        u_lo = nozzle_thrust(config.min_Pc, P_amb, config) / config.throttle_scale;
        u_hi = nozzle_thrust(config.max_Pc, P_amb, config) / config.throttle_scale;
        m_full = config.m_dry + config.m_fuel0 + config.m_ox0;
        mdot = mf + mo;
        if lit && mdot > 0
            perf = sprintf([' mdot %.3f kg/s (fuel %.3f, ox %.3f)\n' ...
                ' C_F %.3f  Isp %.0f s  c* %.0f m/s\n'], mdot, mf, mo, ...
                F / (Pc * config.A_t), F / (mdot * config.g0), Pc * config.A_t / mdot);
        else
            perf = sprintf(' ENGINE CUT: valve outside %.1f-%.1f deg\n\n', ...
                config.min_alpha_fuel, config.max_alpha_fuel);
        end

        out.String = sprintf([ ...
            'Altitude %.0f m: P_amb %.0f Pa\n' ...
            'Throttle %.3f -> thrust command %.0f N\n' ...
            ' valve command %.2f deg fuel, %.2f deg ox\n' ...
            ' P_c %.2f bar\n' ...
            '%s' ...
            ' delivered (nozzle_thrust) %.0f N, %+.1f %%\n' ...
            ' table thrust at this valve %.0f N (%.3f x)\n' ...
            'Throttle range that stays lit: %.4f-%.3f\n' ...
            'Hover throttle: full %.3f, empty %.3f\n\n' ...
            'Table thrust = %.4f x nozzle_thrust at\n' ...
            ' the pad pressure (rms %.1f N, %d rows)\n' ...
            'c*: steady map %.0f m/s, relight %.0f m/s\n' ...
            'Relight curve: lit at %.2f bar, ends %.3f s\n\n' ...
            'Transient (relight command at 0.05 s)\n%s'], ...
            h, P_amb, u, T_cmd, a_fuel, a_ox, Pc / 1e5, perf, F, ...
            100 * (F - T_cmd) / max(T_cmd, 1), T_table, T_table / max(F, 1), u_lo, u_hi, ...
            m_full * config.g0 / config.throttle_scale, config.m_dry * config.g0 / config.throttle_scale, ...
            eta_fit, rms_fit, height(sweep), cstar_map, cstar_rl, config.Pc_target / 1e5, t_end, tr);

        steady(u, P_amb, a_fuel, F, T_cmd, u_lo);
    end

    function steady(u, P_amb, a_fuel, F, T_cmd, u_lo)
        % thrust map: raw rows (every 15th) against nozzle_thrust on the simulation's P_c spline
        a = linspace(config.min_alpha_fuel, config.max_alpha_fuel, 200);
        Pc_a = pp_eval(config.P_c_data, a);
        F_here = arrayfun(@(p) nozzle_thrust(p, P_amb, config), Pc_a);
        F_pad = arrayfun(@(p) nozzle_thrust(p, P_pad, config), Pc_a);
        cla(axT);  hold(axT, 'on');  grid(axT, 'on');
        k = 1:15:height(sweep);
        plot(axT, sweep.alpha_fuel(k), sweep.thrust(k), 'o', 'Color', [0.3 0.3 0.3], 'MarkerSize', 4);
        plot(axT, a, F_pad, '-', 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
        plot(axT, a, F_here, '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2);
        plot(axT, a, eta_fit * F_pad, ':', 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
        F_op = F;
        if F <= 0
            F_op = NaN;                        % engine cut: no operating point
        end
        plot(axT, a_fuel, F_op, 'kp', 'MarkerFaceColor', 'k', 'MarkerSize', 9);
        xlabel(axT, 'fuel valve angle (deg)');  ylabel(axT, 'thrust (N)');
        title(axT, 'Thrust map', 'FontWeight', 'normal');
        legend(axT, {'thrust\_sweep.csv', 'nozzle\_thrust, pad', 'nozzle\_thrust, here', ...
            sprintf('%.3f x pad', eta_fit), 'operating point'}, 'Location', 'northwest', 'FontSize', 7);

        % throttle command against the thrust delivered at this altitude
        us = linspace(0, 1.2, 121);  Fd = zeros(size(us));
        for k = 1:numel(us)
            ak = throttle2angle(us(k), P_amb, config);
            [~, Pk] = angle2data(ak, config);
            Fd(k) = nozzle_thrust(Pk, P_amb, config);
        end
        cla(axU);  hold(axU, 'on');  grid(axU, 'on');
        plot(axU, us, us * config.throttle_scale, 'k--', 'LineWidth', 1);
        plot(axU, us, Fd, '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.5);
        plot(axU, u, F, 'kp', 'MarkerFaceColor', 'k', 'MarkerSize', 9);
        xline(axU, u_lo, ':', 'lowest lit', 'LabelVerticalAlignment', 'middle');
        xlabel(axU, 'throttle command');  ylabel(axU, 'thrust (N)');
        title(axU, sprintf('Command (dashed) and delivered, T = %.0f N', T_cmd), 'FontWeight', 'normal');
    end

    function transient(u1, u2, t_step, P_amb, wn, zeta, slew)
        cfg = config;
        cfg.valve_angular_vel = wn;  cfg.valve_damping = zeta;  cfg.max_slew_rate = slew;
        dt = cfg.dt;  t_cmd = 0.05;  N = round((t_step + 1.0) / dt) + 1;
        a_run = [throttle2angle(u1, P_amb, cfg), throttle2angle(u2, P_amb, cfg)];
        mode = struct('phase', 1, 't_start', 0, 'has_relit', false);
        vs = [cfg.alpha_closed; 0];
        L = zeros(N, 8);                       % t, phase, valve, P_c, thrust, mdot, lit, valve command
        for k = 1:N
            t = (k - 1) * dt;
            u = u1 + (u2 - u1) * (t >= t_step);
            % as Run_sim: 'lit' from the current phase, then the phase update, then the step
            [~, ~, ~, ~, ~, ~, lit] = Engine_dynamics_fn(u, 0, 0, cfg.r_dry, cfg.r_engine, vs, ...
                mode.phase, max(t - mode.t_start, 0), true, P_amb, cfg);
            if gate.Value && ~gate_in_code && mode.phase == 2
                lit = lit && vs(1) >= cfg.min_alpha_fuel;
            end
            mode = engine_phase_logic(mode, t, t >= t_cmd, lit);
            [Fb, ~, Pc, mo, mf, vdot] = Engine_dynamics_fn(u, 0, 0, cfg.r_dry, cfg.r_engine, vs, ...
                mode.phase, max(t - mode.t_start, 0), true, P_amb, cfg);
            cmd = [cfg.alpha_closed, cfg.alpha_relight, a_run(1 + (t >= t_step))];
            L(k, :) = [t, mode.phase, vs(1), Pc, norm(Fb), mo + mf, lit, cmd(mode.phase)];
            vs = vs + dt * vdot;               % explicit Euler (Run_sim uses RK4: same to plotting accuracy)
        end

        % summary: when phase 2 reported lit, where the valve was, and what followed
        k2 = find(L(:, 2) == 2, 1);  k3 = find(L(:, 2) == 3, 1);
        if isempty(k2)
            tr = sprintf(' no relight\n');
        elseif isempty(k3)
            tr = sprintf(' relight from %.3f s; never reported lit\n', L(k2, 1));
        else
            tr = sprintf(' lit at %.3f s, valve %.1f deg (map from %.1f)\n', ...
                L(k3, 1), L(k3, 3), cfg.min_alpha_fuel);
            k_out = find(L(k3:end, 2) == 1, 1) + k3 - 1;
            if ~isempty(k_out)
                tr = [tr sprintf(' FLAME-OUT at %.4f s: valve outside the\n map, and the one relight is used\n', L(k_out, 1))];
            else
                tr = [tr sprintf(' hand-over: mdot %.3f -> %.3f kg/s\n', L(k3 - 1, 6), L(k3, 6))];
                ks = find(L(:, 1) >= t_step, 1);
                [~, P2] = angle2data(a_run(2), cfg);
                F0 = L(ks - 1, 5);  F1 = nozzle_thrust(P2, P_amb, cfg);   % steady thrust after the step
                if abs(F1 - F0) > 1
                    d = abs(L(ks:end, 5) - F0);
                    k10 = find(d >= 0.1 * abs(F1 - F0), 1);  k90 = find(d >= 0.9 * abs(F1 - F0), 1);
                    if isempty(k90)
                        tr = [tr sprintf(' step %.0f -> %.0f N: not at 90 %% in 1 s\n', F0, F1)];
                    else
                        tr = [tr sprintf(' step %.0f -> %.0f N: 10-90 %% in %.3f s\n', F0, F1, ...
                            L(ks + k90 - 1, 1) - L(ks + k10 - 1, 1))];
                    end
                end
            end
        end

        cla(axV);  hold(axV, 'on');  grid(axV, 'on');
        plot(axV, L(:, 1), L(:, 8), 'k--', 'LineWidth', 1);
        plot(axV, L(:, 1), L(:, 3), 'LineWidth', 1.5);
        yline(axV, cfg.min_alpha_fuel, ':', 'map starts', 'LabelHorizontalAlignment', 'left');
        ylabel(axV, 'fuel valve (deg)');
        title(axV, 'Valve command (dashed) and angle: relight at 0.05 s, then the throttle step', ...
            'FontWeight', 'normal');
        two_sided(axP, L(:, 1), L(:, 4) / 1e5, 'P_c (bar)', L(:, 5), 'thrust (N)', @plot);
        title(axP, 'Chamber pressure and thrust', 'FontWeight', 'normal');
        two_sided(axF, L(:, 1), L(:, 2), 'phase', L(:, 6), 'mdot (kg/s)', @stairs);
        title(axF, 'Engine phase (1 off, 2 relight, 3 running) and propellant flow', 'FontWeight', 'normal');
        yyaxis(axF, 'left');  ylim(axF, [0.5 3.5]);
        xlabel(axF, 't (s)');
        for ax = [axV axP axF]
            xline(ax, t_step, ':', 'HandleVisibility', 'off');
            xlim(ax, [0 L(end, 1)]);
        end
    end

    function two_sided(ax, t, yl, name_l, yr, name_r, plot_l)
        % with two y-axes, cla clears only the active side, so clear each side in turn
        yyaxis(ax, 'left');   cla(ax);  hold(ax, 'on');  plot_l(ax, t, yl, 'LineWidth', 1.5);  ylabel(ax, name_l);
        yyaxis(ax, 'right');  cla(ax);  hold(ax, 'on');  plot(ax, t, yr, 'LineWidth', 1.2);    ylabel(ax, name_r);
        grid(ax, 'on');
    end
end
