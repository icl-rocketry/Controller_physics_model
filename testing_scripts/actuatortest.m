function actuatortest()
% ACTUATORTEST  Interactive check of the engine-gimbal and grid-fin actuator models, laid out like
% gridfintest. Each actuator is driven on its own by a step or a sine and integrated with RK4 at
% config.dt, as in the simulation, through Engine_gimbal_dynamics_fn and GF_actuator_dynamic_fn.
%   Middle: gimbal angle against the command, then its acceleration (limits dotted) and rate.
%   Right:  grid-fin angle against the command, then the fin error against the backlash band.
% Dragging a slider updates the labels and the predictions in the readout. Releasing it reruns
% the responses. The sliders and the check box change a local copy of config only.

    config = make_config();
    lim = config.gimbal_max_angle;

    % is an end stop already in Engine_gimbal_dynamics_fn? (angle just past the limit, at rest)
    sd = Engine_gimbal_dynamics_fn([lim + 0.01; 0; 0; 0], [lim; 0], config);
    stop_in_code = sd(2) < -10 * max(config.gimbal_max_accel, config.gimbal_wn^2 * 0.01);

    % sliders: name, unit, min, max, initial value, label format, slider value -> parameter
    lin = @(v) v;
    lg = @(v) 10.^v;                       % logarithmic slider
    snap = @(v) v .* (v >= 0.05);          % frequencies below 0.05 Hz mean a step
    spec = {'Gimbal command',               'deg',     0.05, 10, 3,                                 '%.2f', lin
            'Gimbal frequency (0 = step)',  'Hz',      0,     3, 0,                                 '%.2f', snap
            'Gimbal max acceleration',      'deg/s^2', 1,     4, log10(rad2deg(config.gimbal_max_accel)), '%.0f', lg
            'Gimbal max rate',              'deg/s',   10,  300, rad2deg(config.gimbal_max_rate),   '%.0f', lin
            'Gimbal natural frequency',     'rad/s',   2,    60, config.gimbal_wn,                  '%.1f', lin
            'Gimbal damping ratio',         '',        0.2, 1.5, config.gimbal_zeta,                '%.2f', lin
            'Fin command',                  'deg',     0.1,  20, 5,                                 '%.1f', lin
            'Fin frequency (0 = step)',     'Hz',      0,    20, 0,                                 '%.2f', snap
            'Hinge moment on the fin',      'N m',     -2,    2, 0,                                 '%.2f', lin
            'Gear backlash (dead zone)',    'deg',     0,     3, rad2deg(config.dead_zone),         '%.2f', lin};

    f = figure('Name', 'Actuators', 'NumberTitle', 'off', 'Color', 'w', 'Position', [40 40 1500 820]);
    axG1 = axes('Parent', f, 'Position', [0.28 0.55 0.32 0.38]);   % gimbal angle
    axG2 = axes('Parent', f, 'Position', [0.28 0.07 0.32 0.38]);   % gimbal acceleration and rate
    axF1 = axes('Parent', f, 'Position', [0.66 0.55 0.32 0.38]);   % fin angle
    axF2 = axes('Parent', f, 'Position', [0.66 0.07 0.32 0.38]);   % fin error
    gsum = '';  fsum = '';                                         % response summaries for the readout

    % controls (as gridfintest), plus the end-stop switch
    n = size(spec, 1);
    lbl = gobjects(n, 1);  sld = gobjects(n, 1);
    for i = 1:n
        yp = 800 - 42 * i;
        lbl(i) = uicontrol(f, 'Style', 'text', 'Position', [20 yp+19 300 17], ...
            'HorizontalAlignment', 'left', 'BackgroundColor', 'w');
        sld(i) = uicontrol(f, 'Style', 'slider', 'Position', [20 yp 300 18], 'Min', spec{i,3}, ...
            'Max', spec{i,4}, 'Value', min(max(spec{i,5}, spec{i,3}), spec{i,4}), ...
            'Callback', @(~, ~) redraw(true));
        addlistener(sld(i), 'ContinuousValueChange', @(~, ~) redraw(false));
    end
    stopbox = uicontrol(f, 'Style', 'checkbox', 'Position', [20 800 - 42 * (n + 1) + 14 340 20], ...
        'String', sprintf('Gimbal end stops at +-%.0f deg (proposed fix)', rad2deg(lim)), ...
        'BackgroundColor', 'w', 'Value', double(stop_in_code), 'Callback', @(~, ~) redraw(true));
    if stop_in_code
        set(stopbox, 'Enable', 'off', 'String', 'End stops: already in Engine_gimbal_dynamics_fn');
    end
    out = uicontrol(f, 'Style', 'text', 'Position', [20 8 345 318], 'HorizontalAlignment', 'left', ...
        'FontName', 'FixedWidth', 'FontSize', 8, 'BackgroundColor', 'w');
    redraw(true);

    function redraw(full)
        p = zeros(1, n);
        for j = 1:n
            p(j) = spec{j,7}(sld(j).Value);
            lbl(j).String = sprintf(['%s: ' spec{j,6} ' %s'], spec{j,1}, p(j), spec{j,2});
        end
        cfg = config;
        cfg.gimbal_max_accel = deg2rad(p(3));  cfg.gimbal_max_rate = deg2rad(p(4));
        cfg.gimbal_wn = p(5);  cfg.gimbal_zeta = p(6);  cfg.dead_zone = deg2rad(p(10));
        H = p(9);
        [e_static, parts] = static_error(cfg, H);
        if full
            gsum = run_gimbal(cfg, deg2rad(p(1)), p(2));
            fsum = run_fin(cfg, deg2rad(p(7)), p(8), H, e_static);
        end

        % predictions from the model's equations
        A = deg2rad(p(1));  a = cfg.gimbal_max_accel;  wn = cfg.gimbal_wn;  z = cfg.gimbal_zeta;
        w_bw = wn * sqrt(1 - 2 * z^2 + sqrt(4 * z^4 - 4 * z^2 + 2));   % second-order -3 dB bandwidth
        H_max = cfg.gear_ratio * min(cfg.tau_max, cfg.tau_stall);
        if H == 0
            fin_static = sprintf(' no hinge moment: the fin rests anywhere\n   within +-%.2f deg (the backlash)\n', ...
                rad2deg(cfg.dead_zone / 2));
        elseif abs(H) >= H_max
            fin_static = sprintf(' hinge moment beyond what the motor\n   holds: the fin is back-driven\n');
        else
            fin_static = sprintf(' predicted static error %+.3f deg\n   (backlash %+.2f, gear %+.3f, motor %+.3f)\n', ...
                rad2deg(e_static), rad2deg(parts));
        end
        out.String = sprintf([ ...
            'GIMBAL (one axis; the other is the same)\n' ...
            ' steps above %.3f deg saturate the accel\n' ...
            ' accel-limited bandwidth at %.2f deg:\n' ...
            '   sqrt(a_max/A) = %.2f rad/s (%.2f Hz)\n' ...
            ' linear -3 dB bandwidth %.1f rad/s (%.2f Hz)\n' ...
            '%s\n' ...
            'GRID FIN (motor PD, gear, backlash)\n' ...
            '%s' ...
            ' largest hinge moment held %.1f N m\n' ...
            ' fastest fin rate (motor no-load) %.0f deg/s\n' ...
            '%s'], ...
            rad2deg(a / wn^2), p(1), sqrt(a / A), sqrt(a / A) / (2 * pi), w_bw, w_bw / (2 * pi), gsum, ...
            fin_static, H_max, rad2deg(cfg.omega_no_load / cfg.gear_ratio), fsum);
    end

    function s = run_gimbal(cfg, A, fr)
        if fr == 0
            T = min(max([1.5, 8 * sqrt(A / cfg.gimbal_max_accel), 8 / (cfg.gimbal_zeta * cfg.gimbal_wn)]), 15);
            cmd = @(t) A + 0 * t;
        else
            T = min(max(3 / fr, 1), 30);
            cmd = @(t) A * sin(2 * pi * fr * t);
        end
        [t, X, D] = integrate(@(x, t) gimbal_rhs(x, cmd(t), cfg), zeros(4, 1), T, cfg.dt);
        c = cmd(t);
        y = X(1, :);
        sat = 100 * mean(abs(D(2, :)) >= 0.999 * cfg.gimbal_max_accel);
        if fr == 0
            k10 = find(y >= 0.1 * A, 1);  k90 = find(y >= 0.9 * A, 1);
            k_out = find(abs(y - A) > 0.02 * A, 1, 'last');
            if isempty(k90)
                rise = sprintf('never reaches 90 %%');
            else
                rise = sprintf('10-90 %.3f s', t(k90) - t(k10));
            end
            if isempty(k_out)
                settle = 'settled';
            elseif k_out < numel(t)
                settle = sprintf('settles %.2f s', t(k_out + 1));
            else
                settle = 'not settled';        % still outside 2 % at the end of the window
            end
            s = sprintf([' step: %s, overshoot %.0f %%\n' ...
                ' peak %.2f deg (limit %.0f), %s\n' ...
                ' accel saturated %.0f %% of the time\n'], ...
                rise, 100 * (max(y) - A) / A, rad2deg(max(abs(y))), rad2deg(lim), settle, sat);
        else
            [gain, phase] = sine_fit(t, y, fr, A);
            s = sprintf([' sine: gain %.3f, phase %+.0f deg\n' ...
                ' peak %.2f deg (limit %.0f)\n' ...
                ' accel saturated %.0f %% of the time\n'], gain, phase, rad2deg(max(abs(y))), rad2deg(lim), sat);
        end

        cla(axG1);  hold(axG1, 'on');  grid(axG1, 'on');
        plot(axG1, t, rad2deg(c), 'k--', 'LineWidth', 1);
        plot(axG1, t, rad2deg(y), 'LineWidth', 1.5);
        yline(axG1, rad2deg(lim), ':', 'limit');
        yline(axG1, -rad2deg(lim), ':');
        ylabel(axG1, 'gimbal angle (deg)');
        title(axG1, 'Engine gimbal: command (dashed) and angle', 'FontWeight', 'normal');
        two_sided(axG2, t, rad2deg(D(2, :)), 'acceleration (deg/s^2)', rad2deg(X(2, :)), 'rate (deg/s)');
        yyaxis(axG2, 'left');
        yline(axG2, rad2deg(cfg.gimbal_max_accel), ':');
        yline(axG2, -rad2deg(cfg.gimbal_max_accel), ':');
        xlabel(axG2, 't (s)');
        title(axG2, 'Acceleration (limits dotted) and rate', 'FontWeight', 'normal');
    end

    function d = gimbal_rhs(x, c, cfg)
        d = Engine_gimbal_dynamics_fn(x, [c; 0], cfg);
        if stopbox.Value && ~stop_in_code
            % proposed end stop: a stiff, well-damped contact past +-gimbal_max_angle. It is
            % structure, so the servo's acceleration and rate limits do not apply to it.
            w_s = 2 * pi * 50;
            for j = [1 3]
                over = x(j) - min(max(x(j), -lim), lim);
                if over ~= 0
                    d(j + 1) = d(j + 1) - w_s^2 * over - 2 * 0.7 * w_s * x(j + 1);
                end
            end
        end
    end

    function s = run_fin(cfg, A, fr, H, e_static)
        if fr == 0
            T = 0.3;  cmd = @(t) A + 0 * t;
        else
            T = min(max(3 / fr, 0.3), 30);  cmd = @(t) A * sin(2 * pi * fr * t);
        end
        [t, X] = integrate(@(x, t) GF_actuator_dynamic_fn(x, cmd(t), H, cfg), zeros(4, 1), T, cfg.dt);
        c = cmd(t);
        y = X(3, :);                           % fin (load) angle
        e = rad2deg(y - c);
        if fr == 0
            k10 = find(y >= 0.1 * A, 1);  k90 = find(y >= 0.9 * A, 1);
            if isempty(k90)
                rise = sprintf('never reaches 90 %%');
            else
                rise = sprintf('10-90 %.1f ms', 1e3 * (t(k90) - t(k10)));
            end
            tail = t >= 0.8 * T;
            s = sprintf([' step: %s, overshoot %.0f %%\n' ...
                ' error, last 20 %%: mean %+.3f, p-p %.3f deg\n'], ...
                rise, 100 * (max(y) - A) / A, mean(e(tail)), max(e(tail)) - min(e(tail)));
        else
            [gain, phase] = sine_fit(t, y, fr, A);
            s = sprintf(' sine: gain %.3f, phase %+.0f deg\n', gain, phase);
        end

        cla(axF1);  hold(axF1, 'on');  grid(axF1, 'on');
        plot(axF1, t, rad2deg(c), 'k--', 'LineWidth', 1);
        plot(axF1, t, rad2deg(y), 'LineWidth', 1.5);
        plot(axF1, t, rad2deg(X(1, :) / cfg.gear_ratio), ':', 'LineWidth', 1.2);
        ylabel(axF1, 'fin angle (deg)');
        title(axF1, 'Grid fin: command (dashed), fin, motor/gear ratio (dotted)', 'FontWeight', 'normal');
        cla(axF2);  hold(axF2, 'on');  grid(axF2, 'on');
        plot(axF2, t, e, 'LineWidth', 1.5);
        yline(axF2, rad2deg(cfg.dead_zone / 2), ':');
        yline(axF2, -rad2deg(cfg.dead_zone / 2), ':');
        if H ~= 0
            yline(axF2, rad2deg(e_static), '--', 'predicted');
        end
        ylabel(axF2, 'fin - command (deg)');  xlabel(axF2, 't (s)');
        title(axF2, 'Fin error (backlash band dotted)', 'FontWeight', 'normal');
    end

    function [e, parts] = static_error(cfg, H)
        % fin - command at rest under a steady hinge moment H, from GF_actuator_dynamic_fn:
        % load: tau_trans = -H; motor: tau_m = tau_trans / N = tau_stall * V / Vmax with V = Kp * e_m
        parts = [sign(H) * cfg.dead_zone / 2, ...                        % take up the backlash
                 H / cfg.torsional_gear_stiffness, ...                   % gear compliance
                 H * cfg.Vmax / (cfg.gear_ratio^2 * cfg.tau_stall * cfg.Kp)];   % motor PD stiffness
        e = sum(parts);
    end

    function [gain, phase] = sine_fit(t, y, fr, A)
        % least-squares fit of the last two periods: y = a sin(wt) + b cos(wt) + c
        m = t >= t(end) - 2 / fr;
        M = [sin(2 * pi * fr * t(m))', cos(2 * pi * fr * t(m))', ones(nnz(m), 1)];
        k = M \ y(m)';
        gain = hypot(k(1), k(2)) / A;
        phase = atan2d(k(2), k(1));            % negative = lag behind the command
    end

    function [t, X, D] = integrate(rhs, x0, T, dt)
        % classical RK4 at a fixed step, as dynamics_step; D holds the derivative at each sample
        N = round(T / dt) + 1;
        t = (0:N - 1) * dt;  X = zeros(numel(x0), N);  D = X;  x = x0;
        for k = 1:N
            k1 = rhs(x, t(k));
            X(:, k) = x;  D(:, k) = k1;
            k2 = rhs(x + dt / 2 * k1, t(k) + dt / 2);
            k3 = rhs(x + dt / 2 * k2, t(k) + dt / 2);
            k4 = rhs(x + dt * k3, t(k) + dt);
            x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        end
    end

    function two_sided(ax, t, yl, name_l, yr, name_r)
        % with two y-axes, cla clears only the active side, so clear each side in turn
        yyaxis(ax, 'left');   cla(ax);  hold(ax, 'on');  plot(ax, t, yl, 'LineWidth', 1.2);  ylabel(ax, name_l);
        yyaxis(ax, 'right');  cla(ax);  hold(ax, 'on');  plot(ax, t, yr, 'LineWidth', 1.2);  ylabel(ax, name_r);
        grid(ax, 'on');
    end
end
