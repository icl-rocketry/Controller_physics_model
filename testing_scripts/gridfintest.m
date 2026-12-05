function gridfintest()
% GRIDFINTEST  Interactive check of grid_fin_aero_coeffs: the force on each grid fin
% (body axes, N) and their moment about the CoM, for a chosen airspeed, angle of attack,
% roll rate and fin deflections. Geometry and reference areas come from make_config.

    config = make_config();
    fits = config.Tables.aerosplinefits;
    h = 3000;                                                          % altitude above the pad (m)
    [rho, ~, ~, a] = standard_atm_function(h, config.h_pad);
    r_cg = Get_inertia_and_mass(config.m_fuel0, config.m_ox0, config); % full tanks
    x_cg = r_cg(1);

    % fin geometry as in grid_fin_aero_coeffs (body axes, origin at the CoM)
    G = [0, 2*pi/3, 4*pi/3];                                           % fin positions round the body
    x_f = config.x_gridfin - x_cg;
    R_c = config.R_rocket + config.span_gridfins / 2;                  % radius where the fin force acts
    r_fin = [x_f * [1 1 1]; R_c * sin(G); R_c * cos(G)];
    hinge = [x_f * [1 1 1]; config.R_rocket * sin(G); config.R_rocket * cos(G)];
    w = config.S_ref_GF / config.span_gridfins;                        % drawn width, if S_ref_GF is the frontal area
    panel = [zeros(1, 4); w/2 * [-1 1 1 -1]; config.span_gridfins * [0 0 1 1]]; % fin axes: x through the cells, z radial

    % sliders: name, unit, min, max, initial value
    spec = {'Airspeed',         'm/s',    10, 300, 200
            'Angle of attack',  'deg',   -20,  20,   0
            'Roll rate',        'rad/s', -20,  20,   0
            'Fin 1 deflection', 'deg',   -20,  20,   0
            'Fin 2 deflection', 'deg',   -20,  20,   0
            'Fin 3 deflection', 'deg',   -20,  20,   0};

    % fixed arrow scale: the largest fin force the sliders allow is drawn 1 m long,
    % so the arrows grow with V^2 instead of being rescaled at every speed
    alpha_grid = 0:0.5:50;
    C_max = max(hypot(pp_eval(fits.CLfit, alpha_grid), pp_eval(fits.CDfit, alpha_grid)));
    F_ref = C_max * 0.5 * rho * spec{1, 4}^2 * config.S_ref_GF;

    % figure: body from the nose to the gimbal pivot, CoM at the origin, fixed limits
    f = figure('Name', 'Grid-fin forces', 'NumberTitle', 'off', 'Color', 'w', 'Position', [100 100 1200 700]);
    ax = axes('Parent', f, 'Position', [0.32 0.07 0.65 0.86]);
    hold(ax, 'on'); grid(ax, 'on'); view(ax, 35, 20);
    x_nose = -x_cg;  x_tail = config.r_engine(1) - x_cg;
    set(ax, 'DataAspectRatio', [1 1 1], 'XLim', [x_tail - 1.1, x_nose + 0.2], 'YLim', [-1.3 1.3], 'ZLim', [-1.3 1.3]);
    xlabel(ax, 'x_B (m, towards the nose)'); ylabel(ax, 'y_B (m)'); zlabel(ax, 'z_B (m)');
    title(ax, sprintf('Fin forces (green, 1 m = %.0f N), relative wind (blue), CoM (+)', F_ref));
    [Yb, Zb, Xb] = cylinder(config.R_rocket, 40);
    surf(ax, x_tail + (x_nose - x_tail) * Xb, Yb, Zb, 'FaceColor', [0.8 0.8 0.8], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    plot3(ax, 0, 0, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 1.5);
    fin = gobjects(3, 1);
    for k = 1:3
        fin(k) = patch(ax, zeros(4, 1), zeros(4, 1), zeros(4, 1), [0.3 0.3 0.3], 'FaceAlpha', 0.5);
    end
    arrows = quiver3(ax, r_fin(1,:), r_fin(2,:), r_fin(3,:), zeros(1, 3), zeros(1, 3), zeros(1, 3), 0, ...
        'Color', [0 0.6 0], 'LineWidth', 2, 'MaxHeadSize', 0.5);
    wind = quiver3(ax, x_tail - 1, 0, 0, 0, 0, 0, 0, 'Color', 'b', 'LineWidth', 1.5);

    % controls (redraw while dragging) and the readout
    n = size(spec, 1);
    lbl = gobjects(n, 1);  sld = gobjects(n, 1);
    for i = 1:n
        y = 650 - 50 * i;
        lbl(i) = uicontrol(f, 'Style', 'text', 'Position', [20 y+20 300 18], ...
            'HorizontalAlignment', 'left', 'BackgroundColor', 'w');
        sld(i) = uicontrol(f, 'Style', 'slider', 'Position', [20 y 300 20], 'Min', spec{i,3}, ...
            'Max', spec{i,4}, 'Value', spec{i,5}, 'Callback', @(~, ~) redraw());
        addlistener(sld(i), 'ContinuousValueChange', @(~, ~) redraw());
    end
    out = uicontrol(f, 'Style', 'text', 'Position', [20 20 330 300], 'HorizontalAlignment', 'left', ...
        'FontName', 'FixedWidth', 'BackgroundColor', 'w');
    redraw();

    function redraw()
        v = [sld.Value];
        for j = 1:n
            lbl(j).String = sprintf('%s: %.1f %s', spec{j,1}, v(j), spec{j,2});
        end
        V = v(1);  alpha = deg2rad(v(2));  p = v(3);  d = deg2rad(v(4:6));
        V_B = V * [-cos(alpha); 0; sin(alpha)];                     % tail first; alpha as in Aerodynamic_forces
        q = 0.5 * rho * V^2;
        [CF, CM] = grid_fin_aero_coeffs(V_B, [p; 0; 0], q, x_cg, config.span_gridfins, ...
            config.S_ref_GF, config.S_ref, config.L_ref, config.R_rocket, config.x_gridfin, ...
            d(:), rho, fits);
        F = CF * (q * config.S_ref);                                % N, one column per fin
        M = sum(CM, 2) * (q * config.S_ref * config.L_ref);         % N m about the CoM

        for j = 1:3                                                 % same rotations as grid_fin_aero_coeffs
            RBH = [1 0 0; 0 cos(G(j)) -sin(G(j)); 0 sin(G(j)) cos(G(j))];
            RHF = [cos(d(j)) sin(d(j)) 0; -sin(d(j)) cos(d(j)) 0; 0 0 1];
            P = RBH' * RHF' * panel + hinge(:, j);
            set(fin(j), 'XData', P(1,:)', 'YData', P(2,:)', 'ZData', P(3,:)');
        end
        set(arrows, 'UData', F(1,:) / F_ref, 'VData', F(2,:) / F_ref, 'WData', F(3,:) / F_ref);
        u = -0.8 * V_B / V;                                         % air velocity relative to the body
        set(wind, 'UData', u(1), 'VData', u(2), 'WData', u(3));

        out.String = sprintf(['h = %.0f m   rho = %.3f kg/m^3\nMach %.2f   q = %.0f Pa\n\n' ...
            'Force on each fin, body axes (N)\n' ...
            '             x        y        z\n' ...
            'fin 1 %8.2f %8.2f %8.2f\nfin 2 %8.2f %8.2f %8.2f\nfin 3 %8.2f %8.2f %8.2f\n' ...
            'total %8.2f %8.2f %8.2f\n\n' ...
            'Moment about the CoM (N m)\n' ...
            '      %8.2f %8.2f %8.2f'], h, rho, V / a, q, F, sum(F, 2), M);
    end
end