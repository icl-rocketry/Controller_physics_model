function test_Aerodynamic_forces()
% TEST_AERODYNAMIC_FORCES  Interactive check of the whole aerodynamic model, laid out like
% gridfintest: the body tables (Aerodynamic_coeffs) and the three grid fins
% (grid_fin_aero_coeffs), all through Aerodynamic_forces exactly as the simulation calls it.
%   Left:   sliders and a readout. Dragging a slider updates the picture and the readout;
%           releasing it also recomputes the three graphs.
%   Middle: body force (red, drawn at the table's centre of pressure), fin forces (green),
%           relative wind (blue) and CoM (+), in the structural frame (x from the nose tip).
%   Right:  the run-time tables against the raw RETALT data they were fitted to (accuracy),
%           the centre of pressure against the CoM, and the pitching moment against
%           incidence (static stability).
% The last slider moves the body's centre of pressure towards the tail. It is a what-if for
% the transfer of RETALT1's data to Horatio: 2.64 m keeps RETALT1's distance from the
% leading (base) end instead of from the nose (code review, Part 1, 1.7).

    config = make_config();
    config.wind_I = [0; 0; 0];                 % the sliders set the relative wind directly
    fits = config.Tables.aerosplinefits;

    % raw data the run-time tables were fitted to, on its (Mach, alpha) grid
    T = readtable("B0000.xlsx", "VariableNamingRule", "preserve");
    raw.M = unique(T.("MACH"));  raw.a = unique(T.("ALPHA DSC"));
    [~, iM] = ismember(T.("MACH"), raw.M);  [~, iA] = ismember(T.("ALPHA DSC"), raw.a);
    on_grid = @(c) accumarray([iM, iA], c, [numel(raw.M), numel(raw.a)], @mean, NaN);
    raw.CA = on_grid(T.("CA"));  raw.CN = on_grid(T.("CN"));  raw.CMy = on_grid(T.("CMy"));

    % largest difference between the run-time tables and the data, over the incidences the
    % tables cover (the data run from -10 deg; LoadAeroTables keeps 0 to 10 deg)
    in_table = raw.a >= fits.alpha_deg(1) & raw.a <= fits.alpha_deg(end);
    [AA, MM] = meshgrid(raw.a(in_table), raw.M);
    worst = cell(3, 1);  cnames = {'CA', 'CN', 'CMy'};
    for ic = 1:3
        e = lookup_all(cnames{ic}, MM, AA) - raw.(cnames{ic})(:, in_table);
        [emax, kw] = max(abs(e(:)));
        worst{ic} = sprintf('%-3s %.3f (M %.2f, %.1f deg)', cnames{ic}, emax, MM(kw), AA(kw));   % largest |table - data|
    end

    % sliders: name, unit, min, max, initial value, label format
    spec = {'Airspeed',              'm/s',     10,  300,  150, '%.0f'
            'Altitude above pad',    'm',        0, 3000, 1000, '%.0f'
            'Angle of attack',       'deg',    -20,   20,    5, '%.1f'
            'Wind azimuth',          'deg',   -180,  180,    0, '%.0f'
            'Roll rate',             'rad/s',  -20,   20,    0, '%.1f'
            'Pitch rate',            'rad/s',   -3,    3,    0, '%.2f'
            'Fin 1 deflection',      'deg',    -20,   20,    0, '%.1f'
            'Fin 2 deflection',      'deg',    -20,   20,    0, '%.1f'
            'Fin 3 deflection',      'deg',    -20,   20,    0, '%.1f'
            'Propellant left',       '%',        0,  100,  100, '%.0f'
            'CP shift towards tail', 'm',        0,    3,    0, '%.2f'};

    % fin geometry as in grid_fin_aero_coeffs, in the structural frame (origin at the nose tip)
    G = [0, 2*pi/3, 4*pi/3];
    R_c = config.R_rocket + config.span_gridfins / 2;                  % radius where the fin force acts
    r_fin = [config.x_gridfin * [1 1 1]; R_c * sin(G); R_c * cos(G)];
    hinge = [config.x_gridfin * [1 1 1]; config.R_rocket * sin(G); config.R_rocket * cos(G)];
    w = config.S_ref_GF / config.span_gridfins;                        % drawn width, if S_ref_GF is the frontal area
    panel = [zeros(1, 4); w/2 * [-1 1 1 -1]; config.span_gridfins * [0 0 1 1]];
    x_tail = config.r_engine(1);

    % fixed arrow scale: the largest force the sliders allow (300 m/s at the pad) is 1 m long
    rho0 = standard_atm_function(0, config.h_pad);
    q_max = 0.5 * rho0 * spec{1, 4}^2;
    alpha_grid = 0:0.5:50;
    C_fin = max(hypot(pp_eval(fits.CLfit, alpha_grid), pp_eval(fits.CDfit, alpha_grid)));
    C_body = max(hypot(fits.CA_static(:), fits.CN_static(:)));
    F_ref = q_max * max(C_fin * config.S_ref_GF, C_body * config.S_ref);

    % figure: the same layout as gridfintest, with a column of graphs on the right
    f = figure('Name', 'Aerodynamic forces', 'NumberTitle', 'off', 'Color', 'w', 'Position', [40 40 1500 820]);
    ax = axes('Parent', f, 'Position', [0.27 0.07 0.42 0.86]);
    hold(ax, 'on'); grid(ax, 'on'); view(ax, 35, 20);
    set(ax, 'DataAspectRatio', [1 1 1], 'XLim', [x_tail - 1.1, 0.2], 'YLim', [-1.3 1.3], 'ZLim', [-1.3 1.3]);
    xlabel(ax, 'x (m from the nose tip)'); ylabel(ax, 'y_B (m)'); zlabel(ax, 'z_B (m)');
    title(ax, sprintf('Body force (red, at CP), fins (green), wind (blue), CoM (+); 1 m = %.0f N', F_ref));
    [Yb, Zb, Xb] = cylinder(config.R_rocket, 40);
    surf(ax, x_tail * (1 - Xb), Yb, Zb, 'FaceColor', [0.8 0.8 0.8], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    com = plot3(ax, 0, 0, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 1.5);
    cp = plot3(ax, 0, 0, 0, 'o', 'Color', [0.85 0 0], 'MarkerFaceColor', [0.85 0 0]);
    cp_alt = plot3(ax, 0, 0, 0, 'o', 'Color', [0.85 0 0], 'MarkerSize', 8);
    fin = gobjects(3, 1);
    for kf = 1:3
        fin(kf) = patch(ax, zeros(4, 1), zeros(4, 1), zeros(4, 1), [0.3 0.3 0.3], 'FaceAlpha', 0.5);
    end
    arrows = quiver3(ax, r_fin(1,:), r_fin(2,:), r_fin(3,:), zeros(1, 3), zeros(1, 3), zeros(1, 3), 0, ...
        'Color', [0 0.6 0], 'LineWidth', 2, 'MaxHeadSize', 0.5);
    body = quiver3(ax, 0, 0, 0, 0, 0, 0, 0, 'Color', [0.85 0 0], 'LineWidth', 2, 'MaxHeadSize', 0.5);
    wind = quiver3(ax, x_tail - 1, 0, 0, 0, 0, 0, 0, 'Color', 'b', 'LineWidth', 1.5);

    axT = axes('Parent', f, 'Position', [0.74 0.71 0.24 0.24]);   % tables against data
    axC = axes('Parent', f, 'Position', [0.74 0.39 0.24 0.24]);   % centre of pressure
    axM = axes('Parent', f, 'Position', [0.74 0.07 0.24 0.24]);   % pitching moment
    mark = gobjects(3, 1);                                        % current incidence on each graph
    on_off = {'off', 'on'};

    % controls (as gridfintest: the picture follows a drag, the graphs follow a release)
    n = size(spec, 1);
    lbl = gobjects(n, 1);  sld = gobjects(n, 1);
    for i = 1:n
        yp = 800 - 42 * i;
        lbl(i) = uicontrol(f, 'Style', 'text', 'Position', [20 yp+19 300 17], ...
            'HorizontalAlignment', 'left', 'BackgroundColor', 'w');
        sld(i) = uicontrol(f, 'Style', 'slider', 'Position', [20 yp 300 18], 'Min', spec{i,3}, ...
            'Max', spec{i,4}, 'Value', spec{i,5}, 'Callback', @(~, ~) redraw(true));
        addlistener(sld(i), 'ContinuousValueChange', @(~, ~) redraw(false));
    end
    out = uicontrol(f, 'Style', 'text', 'Position', [20 8 345 322], 'HorizontalAlignment', 'left', ...
        'FontName', 'FixedWidth', 'FontSize', 8, 'BackgroundColor', 'w');
    redraw(true);

    function redraw(full)
        v = [sld.Value];
        for j = 1:n
            lbl(j).String = sprintf(['%s: ' spec{j,6} ' %s'], spec{j,1}, v(j), spec{j,2});
        end
        V = v(1);  h = v(2);  alpha = deg2rad(v(3));  phi = deg2rad(v(4));
        w_B = [v(5); v(6); 0];  d = deg2rad(v(7:9))';  frac = v(10) / 100;  shift = v(11);

        % mass properties: both tanks at the same fraction of their load
        [r_cg, J, m] = Get_inertia_and_mass(frac * config.m_fuel0, frac * config.m_ox0, config);
        x_cg = r_cg(1);
        [rho, ~, ~, a_snd] = standard_atm_function(h, config.h_pad);
        Mach = V / a_snd;  qbar = 0.5 * rho * V^2;

        % relative wind in body axes: tail first, cross-flow direction set by the azimuth
        V_B = V * [-cos(alpha); sin(alpha) * sin(phi); sin(alpha) * cos(phi)];
        [F, M, F_fin, M_fin] = loads(V_B, w_B, h, d, x_cg);
        F_body = F - sum(F_fin, 2);  M_body = M - M_fin;

        % the body table at this point, read as Aerodynamic_coeffs reads it
        alpha_t = rad2deg(atan2(hypot(V_B(2), V_B(3)), -V_B(1)));
        [CA, CN, CMy] = lookup(Mach, alpha_t);
        if abs(CN) < 1e-4                                       % as Aerodynamic_coeffs: CP at 1 deg
            [~, CN1, CMy1] = lookup(Mach, 1.0);
            x_cp = CMy1 / CN1 * config.L_ref;
        else
            x_cp = CMy / CN * config.L_ref;
        end
        x_alt = x_cp - shift;
        M_alt = M + [0; shift * F_body(3); -shift * F_body(2)];  % same body force, acting at x_alt
        fit_err = [CA, CN, CMy] - raw_point(Mach, alpha_t);

        % checks: moment of the body force about the CoM, and its direction against the cross-flow
        M_chk = cross([x_cp - x_cg; 0; 0], [0; F_body(2:3)]);
        if norm(V_B(2:3)) > 1e-6 && norm(F_body(2:3)) > 1e-9
            ang = acosd(min(max(-(F_body(2:3)' * V_B(2:3)) / (norm(F_body(2:3)) * norm(V_B(2:3))), -1), 1));
        else
            ang = NaN;
        end

        % static pitch stiffness in the pitch plane at this incidence: dM_y/dalpha > 0 restores
        da = deg2rad(0.25);
        [Fp, Mp, Ffp] = loads(V * [-cos(alpha + da); 0; sin(alpha + da)], [0; 0; 0], h, d, x_cg);
        [Fm, Mm, Ffm] = loads(V * [-cos(alpha - da); 0; sin(alpha - da)], [0; 0; 0], h, d, x_cg);
        Fbz = [Fp(3) - sum(Ffp(3, :)), Fm(3) - sum(Ffm(3, :))];
        K = (Mp(2) - Mm(2)) / (2 * da);
        K_alt = K + shift * (Fbz(1) - Fbz(2)) / (2 * da);

        % picture
        set(com, 'XData', x_cg);
        set(cp, 'XData', x_cp);
        set(cp_alt, 'XData', x_alt, 'Visible', on_off{(shift > 0) + 1});
        for j = 1:3                                             % same rotations as grid_fin_aero_coeffs
            RBH = [1 0 0; 0 cos(G(j)) -sin(G(j)); 0 sin(G(j)) cos(G(j))];
            RHF = [cos(d(j)) sin(d(j)) 0; -sin(d(j)) cos(d(j)) 0; 0 0 1];
            P = RBH' * RHF' * panel + hinge(:, j);
            set(fin(j), 'XData', P(1,:)', 'YData', P(2,:)', 'ZData', P(3,:)');
        end
        set(arrows, 'UData', F_fin(1,:) / F_ref, 'VData', F_fin(2,:) / F_ref, 'WData', F_fin(3,:) / F_ref);
        set(body, 'XData', x_cp, 'UData', F_body(1) / F_ref, 'VData', F_body(2) / F_ref, 'WData', F_body(3) / F_ref);
        u = -0.8 * V_B / V;                                     % air velocity relative to the body
        set(wind, 'UData', u(1), 'VData', u(2), 'WData', u(3));

        out.String = sprintf([ ...
            'h %.0f m  rho %.3f  Mach %.2f  q %.2f kPa\n' ...
            'incidence %.1f deg (table 0-%g deg, M %.1f-%.1f)\n' ...
            'CoM x %.3f m  J_yy %.1f kg m^2  m %.1f kg\n' ...
            'Body table  CA %+.3f  CN %+.3f  CMy %+.2f\n' ...
            ' CP x %.2f m from nose (shifted %.2f m)\n' ...
            ' fit - data  CA %+.3f CN %+.3f CMy %+.3f\n' ...
            ' worst  %s\n' ...
            ' worst  %s\n' ...
            'Force, body axes (N)    x        y        z\n' ...
            ' body           %8.1f %8.1f %8.1f\n' ...
            ' fins           %8.1f %8.1f %8.1f\n' ...
            ' total          %8.1f %8.1f %8.1f\n' ...
            'Moment about CoM (N m)\n' ...
            ' body           %8.1f %8.1f %8.1f\n' ...
            ' fins           %8.1f %8.1f %8.1f\n' ...
            ' total          %8.1f %8.1f %8.1f\n' ...
            ' total, CP shifted %5.1f %8.1f %8.1f\n' ...
            'Checks: body M - r_cp x F_N  %.2g N m\n' ...
            '        body F to cross-flow %.1f deg\n' ...
            'Pitch stiffness dM_y/dalpha (> 0 restores)\n' ...
            ' as coded   %+6.0f N m/rad  %s\n' ...
            ' CP shifted %+6.0f N m/rad  %s'], ...
            h, rho, Mach, qbar / 1e3, alpha_t, fits.alpha_deg(end), fits.mach(1), fits.mach(end), ...
            x_cg, J(2, 2), m, CA, CN, CMy, x_cp, x_alt, fit_err, worst{2}, worst{3}, ...
            F_body, sum(F_fin, 2), F, M_body, M_fin, M, M_alt, norm(M_body - M_chk), ang, ...
            K, mode_text(K, J(2, 2)), K_alt, mode_text(K_alt, J(2, 2)));

        if full
            graphs(V, h, d, x_cg, Mach, shift);
        end
        set(mark(1:2), 'Value', alpha_t);
        set(mark(3), 'Value', rad2deg(alpha));
    end

    function graphs(V, h, d, x_cg, Mach, shift)
        % tables against the data, at the data's Mach number nearest to the current one
        [~, kM] = min(abs(raw.M - Mach));
        M_data = raw.M(kM);
        a_fine = linspace(fits.alpha_deg(1), fits.alpha_deg(end), 81);
        [CAf, CNf] = lookup(M_data, a_fine);
        cla(axT);  hold(axT, 'on');  grid(axT, 'on');
        a_in = raw.a(in_table);
        plot(axT, a_in, raw.CN(kM, in_table), 'o', 'Color', [0.85 0 0], 'MarkerSize', 4);
        plot(axT, a_fine, CNf, '-', 'Color', [0.85 0 0], 'LineWidth', 1.2);
        plot(axT, a_in, raw.CA(kM, in_table), 's', 'Color', [0 0.45 0.74], 'MarkerSize', 4);
        plot(axT, a_fine, CAf, '-', 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
        xlabel(axT, 'incidence (deg)');  ylabel(axT, 'coefficient');
        title(axT, sprintf('Tables (lines) against the data (markers), Mach %.2f', M_data), 'FontWeight', 'normal');
        legend(axT, {'C_N data', 'C_N table', 'C_A data', 'C_A table'}, 'Location', 'best', 'FontSize', 7);
        mark(1) = xline(axT, 0, ':k', 'HandleVisibility', 'off');

        % centre of pressure against the CoM (the CP above the CoM line is stable tail first)
        cla(axC);  hold(axC, 'on');  grid(axC, 'on');
        [~, CNc, CMyc] = lookup(Mach, a_fine(2:end));
        x_c = CMyc ./ CNc * config.L_ref;
        plot(axC, a_fine(2:end), x_c, '-', 'Color', [0.85 0 0], 'LineWidth', 1.2);
        pos = raw.a > 0 & in_table;                             % CP is 0/0 at zero incidence
        plot(axC, raw.a(pos), raw.CMy(kM, pos) ./ raw.CN(kM, pos) * config.L_ref, 'o', ...
            'Color', [0.85 0 0], 'MarkerSize', 4);
        if shift > 0
            plot(axC, a_fine(2:end), x_c - shift, '--', 'Color', [0.85 0 0], 'LineWidth', 1.2);
        end
        yline(axC, x_cg, 'k-', 'CoM', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
        yline(axC, config.x_gridfin, ':', 'fins', 'Color', [0 0.6 0], 'LabelHorizontalAlignment', 'left');
        ylim(axC, [x_tail, 0]);
        xlabel(axC, 'incidence (deg)');  ylabel(axC, 'x (m from the nose tip)');
        title(axC, 'Body centre of pressure (dashed: shifted)', 'FontWeight', 'normal');
        mark(2) = xline(axC, 0, ':k', 'HandleVisibility', 'off');

        % pitching moment about the CoM in the pitch plane, at the current speed and fins
        As = -20:1:20;  My = zeros(4, numel(As));
        for k = 1:numel(As)
            [Fk, Mk, Ffk, Mfk] = loads(V * [-cosd(As(k)); 0; sind(As(k))], [0; 0; 0], h, d, x_cg);
            Fbk = Fk - sum(Ffk, 2);
            My(:, k) = [Mk(2) - Mfk(2); Mfk(2); Mk(2); Mk(2) + shift * Fbk(3)];
        end
        cla(axM);  hold(axM, 'on');  grid(axM, 'on');
        plot(axM, As, My(1, :), '-', 'Color', [0.85 0 0], 'LineWidth', 1.2);
        plot(axM, As, My(2, :), '-', 'Color', [0 0.6 0], 'LineWidth', 1.2);
        plot(axM, As, My(3, :), 'k-', 'LineWidth', 1.5);
        names = {'body', 'fins', 'total'};
        if shift > 0
            plot(axM, As, My(4, :), 'k--', 'LineWidth', 1.2);
            names{end + 1} = 'total, CP shifted';
        end
        xlabel(axM, 'angle of attack in the pitch plane (deg)');  ylabel(axM, 'M_y about the CoM (N m)');
        title(axM, 'Pitching moment (rising through 0 = restoring)', 'FontWeight', 'normal');
        legend(axM, names, 'Location', 'best', 'FontSize', 7);
        mark(3) = xline(axM, 0, ':k', 'HandleVisibility', 'off');
    end

    function [F, M, F_fin, M_fin] = loads(V_B, w_B, h, d, x_cg)
        % the simulation's functions, with the body axes as the inertial axes (identity attitude)
        state = [0; 0; h; V_B; 0; 0; 0; 1; w_B; config.m_dry];
        [F, M] = Aerodynamic_forces(state, d, x_cg, config);
        rho_h = standard_atm_function(h, config.h_pad);
        qbar_h = 0.5 * rho_h * (V_B' * V_B);
        [CF, CM] = grid_fin_aero_coeffs(V_B, w_B, qbar_h, x_cg, config.span_gridfins, ...
            config.S_ref_GF, config.S_ref, config.L_ref, config.R_rocket, config.x_gridfin, d, rho_h, fits);
        F_fin = CF * (qbar_h * config.S_ref);                   % N, one column per fin
        M_fin = sum(CM, 2) * (qbar_h * config.S_ref * config.L_ref);
    end

    function [CA, CN, CMy] = lookup(Mach, a_deg)
        % the run-time tables, clamped and interpolated as in Aerodynamic_coeffs
        CA = lookup_all('CA', Mach + 0 * a_deg, a_deg);
        CN = lookup_all('CN', Mach + 0 * a_deg, a_deg);
        CMy = lookup_all('CMy', Mach + 0 * a_deg, a_deg);
    end

    function c = lookup_all(name, Mq, Aq)
        tables = struct('CA', fits.CA_static, 'CN', fits.CN_static, 'CMy', fits.CM_pitch_static);
        Mq = min(max(Mq, fits.mach(1)), fits.mach(end));
        Aq = min(max(Aq, fits.alpha_deg(1)), fits.alpha_deg(end));
        c = interp2(fits.alpha_deg, fits.mach, tables.(name), Aq, Mq, 'linear');
    end

    function c = raw_point(Mach, a_deg)
        % the raw data, bilinear on its own grid (NaN where the data have a gap)
        Mq = min(max(Mach, raw.M(1)), raw.M(end));
        Aq = min(max(a_deg, raw.a(1)), raw.a(end));
        c = [interp2(raw.a, raw.M, raw.CA, Aq, Mq, 'linear'), ...
             interp2(raw.a, raw.M, raw.CN, Aq, Mq, 'linear'), ...
             interp2(raw.a, raw.M, raw.CMy, Aq, Mq, 'linear')];
    end
end

function s = mode_text(K, J)
% the rigid pitch mode that a stiffness K (N m/rad) gives an inertia J (kg m^2)
    if K > 0
        s = sprintf('restores, %.2f rad/s', sqrt(K / J));
    else
        s = sprintf('DIVERGES, %.2f rad/s', sqrt(-K / J));
    end
end
