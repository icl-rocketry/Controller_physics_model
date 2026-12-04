function open = live_view(varargin)
% LIVE_VIEW  Real-time picture of a landing run.
%   live_view(config)                   opens (or resets) the window
%   live_view(t, x, gimbal, thrust)     draws one frame: time (s), rigid-body state (14x1),
%                                       actual gimbal angles [y; z] (rad), thrust (N)
%   open: false once the window has been closed.
%   Called by the 'Live view' block of closed_loop.slx (as an extrinsic function) and by
%   run_simulation's replay. Closing the window stops the drawing, not a Simulink run.
    persistent h
    if nargin == 1
        h = open_window(varargin{1});
        open = true;
        return
    end
    open = ~isempty(h) && isvalid(h.fig);
    if ~open
        return
    end
    [t, x, gimbal, thrust] = varargin{:};
    c = h.config;
    R_BI = quat_to_R_BI(x(7:10));
    r = x(1:3);

    % chase view: true-scale body (nose tip to gimbal pivot) and a plume scaled by thrust
    nose = r + R_BI * (-c.r_dry);                            % structural origin is the nose tip
    tail = r + R_BI * (c.r_engine - c.r_dry);
    t_hat = [cos(gimbal(1)) * cos(gimbal(2)); sin(gimbal(2)); -sin(gimbal(1)) * cos(gimbal(2))];
    plume = tail - R_BI * t_hat * (3 * thrust / c.throttle_scale);   % 3 m at full thrust
    set(h.body, 'XData', [tail(1) nose(1)], 'YData', [tail(2) nose(2)], 'ZData', [tail(3) nose(3)]);
    set(h.plume, 'XData', [tail(1) plume(1)], 'YData', [tail(2) plume(2)], 'ZData', [tail(3) plume(3)]);
    L = 4;
    set(h.ax1, 'XLim', r(1) + [-L L], 'YLim', r(2) + [-L L], 'ZLim', r(3) + [-L L]);
    if r(3) < L                                              % ground in view
        set(h.ground, 'XData', r(1) + L * [-1 1 1 -1]', 'YData', r(2) + L * [-1 -1 1 1]', 'ZData', zeros(4, 1));
    end
    tilt = acosd(min(max(R_BI(3, 1), -1), 1));
    h.title.String = sprintf('t %.2f s   h %.1f m   v_z %.1f m/s   tilt %.1f deg   thrust %.0f N', ...
        t, r(3), x(6), tilt, thrust);

    addpoints(h.path, r(1), r(2), r(3));
    addpoints(h.alt, t, r(3));
    addpoints(h.vz, t, x(6));
    drawnow limitrate
end

function h = open_window(config)
    h.config = config;
    h.fig = figure('Name', 'Horatio landing', 'NumberTitle', 'off', 'Color', 'w', 'Position', [80 80 1200 650]);
    tl = tiledlayout(h.fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    h.ax1 = nexttile(tl, 1, [2 1]);
    hold(h.ax1, 'on');  grid(h.ax1, 'on');  view(h.ax1, 35, 15);
    set(h.ax1, 'DataAspectRatio', [1 1 1]);
    xlabel(h.ax1, 'x (m)');  ylabel(h.ax1, 'y (m)');  zlabel(h.ax1, 'z (m)');
    h.ground = patch(h.ax1, nan(4, 1), nan(4, 1), nan(4, 1), [0.55 0.75 0.55], 'EdgeColor', 'none', 'FaceAlpha', 0.6);
    h.body = plot3(h.ax1, nan(1, 2), nan(1, 2), nan(1, 2), 'k-', 'LineWidth', 5);
    h.plume = plot3(h.ax1, nan(1, 2), nan(1, 2), nan(1, 2), '-', 'Color', [0.95 0.45 0], 'LineWidth', 3);
    h.title = title(h.ax1, '', 'FontWeight', 'normal');

    ax2 = nexttile(tl, 2);
    h.path = animatedline(ax2, 'Color', [0 0.45 0.74], 'LineWidth', 1.5);
    view(ax2, 3);  grid(ax2, 'on');
    xlabel(ax2, 'x (m)');  ylabel(ax2, 'y (m)');  zlabel(ax2, 'altitude (m)');  title(ax2, 'Trajectory');

    ax3 = nexttile(tl, 4);
    yyaxis(ax3, 'left');   h.alt = animatedline(ax3, 'LineWidth', 1.5);  ylabel(ax3, 'altitude (m)');
    yyaxis(ax3, 'right');  h.vz = animatedline(ax3, 'LineWidth', 1.5);   ylabel(ax3, 'v_z (m/s)');
    grid(ax3, 'on');  xlabel(ax3, 't (s)');
end
