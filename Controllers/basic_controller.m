function [u, relight_cmd] = basic_controller(t, x, config)
% BASIC_CONTROLLER  Minimal landing controller that exercises every plant input. Not a flight design.
%   [u, relight_cmd] = basic_controller(t, x, config)
%   x: rigid-body state (14x1), the quantities a navigation filter would supply.
%   u = [throttle; gimbal_y; gimbal_z; fin_1; fin_2; fin_3] (fractions of throttle_scale, rad).
%
%   Ignition:  light when a constant-deceleration stop from the current speed needs all the height left.
%   Vertical:  PI on the descent rate about that profile; thrust kept inside the engine's mapped range.
%   Lateral:   tilt the thrust to damp horizontal velocity and return over the pad.
%   Attitude:  PD on the nose direction, converted to gimbal angles through the thrust moment arm.
%   Roll:      all three fins together oppose the roll rate.
%
%   The integrator and the ignition latch are persistent: run 'clear basic_controller' before a
%   MATLAB-loop run. A MATLAB Function block re-initialises them at the start of each simulation.

    % ---- gains and limits ------------------------------------------------------------------
    a_brake  = 10;              % deceleration of the reference profile (m/s^2)
    v_td     = 1.5;             % touchdown speed (m/s)
    t_light  = 0.5;             % allowance for the relight and the valve opening (s)
    h_flare  = 5;               % height at which the profile reaches v_td (m)
    Kv = 1.2;   Ki = 0.15;      % descent-rate PI (1/s, 1/s^2)
    a_max    = 40;              % largest upward acceleration demand (m/s^2)
    Kvh = 0.5;  Kph = 0.05;     % lateral velocity and position gains (1/s, 1/s^2)
    tilt_max = deg2rad(10);     % largest thrust tilt the lateral loop may ask for
    wn = 0.75;  zeta = 0.9;     % attitude loop (rad/s). With the placeholder gimbal_max_accel = 30 deg/s^2,
                                % wn = 1.0 already diverges: the gimbal cannot follow the airframe's ~3 rad/s
                                % weathervane mode. With a faster gimbal (30 rad/s^2) wn = 1.5 to 3 works.
    K_roll   = 0.1;             % fin deflection per unit roll rate (rad per rad/s)
    fin_max  = deg2rad(10);
    u_margin = 1.05;            % stay 5 % above the lowest thrust in the engine map

    persistent t_prev v_int lit
    if isempty(t_prev)
        t_prev = t;  v_int = 0;  lit = false;
    end
    dt = t - t_prev;
    t_prev = t;

    r = x(1:3);  v = x(4:6);  w = x(11:13);  m = x(14);
    R_BI = quat_to_R_BI(x(7:10));
    b1 = R_BI(:, 1);                                    % nose direction in inertial axes
    [~, ~, P_amb] = standard_atm_function(r(3), config.h_pad);

    % mass properties from the total mass: both tanks drain at the mixture ratio
    m_prop = max(m - config.m_dry, 0);
    [r_cg, J] = Get_inertia_and_mass(m_prop / (1 + config.OF), m_prop * config.OF / (1 + config.OF), config);

    % ---- ignition ----------------------------------------------------------------------------
    v_down = max(-v(3), 0);
    h_ign = (v_down^2 - v_td^2) / (2 * a_brake) + v_down * t_light + h_flare;
    if ~lit && r(3) <= h_ign
        lit = true;
    end

    % ---- vertical: descent rate about v_ref(h) = -sqrt(v_td^2 + 2 a_brake (h - h_flare)) -----
    h_rel = max(r(3) - h_flare, 0);
    v_ref = -sqrt(v_td^2 + 2 * a_brake * h_rel);
    a_ff = 0;                                           % the profile's own deceleration
    if h_rel > 0
        a_ff = a_brake * min(max(v(3) / v_ref, 0), 2);
    end
    e_v = v_ref - v(3);
    a_z = min(max(a_ff + Kv * e_v + Ki * v_int, -0.5 * config.g0), a_max);

    % ---- lateral: desired thrust direction -----------------------------------------------------
    a_h = -Kvh * v(1:2) - Kph * r(1:2);
    a_h_max = tan(tilt_max) * (config.g0 + a_z);
    if norm(a_h) > a_h_max
        a_h = a_h * (a_h_max / norm(a_h));
    end
    d = [a_h; config.g0 + a_z];
    d = d / norm(d);
    if ~lit
        d = [0; 0; 1];                                  % engine off: hold the nose up
    end

    % ---- throttle: vertical demand through the actual tilt, inside the engine map ----------------
    T_cmd = m * (config.g0 + a_z) / max(b1(3), 0.7);
    u_min = u_margin * nozzle_thrust(config.min_Pc, P_amb, config) / config.throttle_scale;
    u1_raw = T_cmd / config.throttle_scale;
    u1 = min(max(u1_raw, u_min), 1);
    % anti-windup: integrate only while the throttle is not pushed further into a limit
    if lit && ~((u1_raw >= 1 && e_v > 0) || (u1_raw <= u_min && e_v < 0))
        v_int = v_int + e_v * dt;
    end

    % ---- attitude -> gimbal -----------------------------------------------------------------------
    e_B = R_BI' * cross(b1, d);                         % rotation (body axes) that takes b1 onto d
    tau_y = J(2, 2) * (wn^2 * e_B(2) - 2 * zeta * wn * w(2));
    tau_z = J(3, 3) * (wn^2 * e_B(3) - 2 * zeta * wn * w(3));
    % Engine_dynamics_fn: tau_y = -arm T sin(gimbal_y) cos(gimbal_z), tau_z = -arm T sin(gimbal_z)
    arm = abs(config.r_engine(1) - r_cg(1));
    T_est = u1 * config.throttle_scale;
    s_max = sin(config.gimbal_max_angle);
    gimbal = [asin(min(max(-tau_y / (arm * T_est), -s_max), s_max));
              asin(min(max(-tau_z / (arm * T_est), -s_max), s_max))];
    if ~lit
        gimbal = [0; 0];
    end

    % ---- roll: equal deflection on all fins gives a roll moment of the same sign -----------------
    fin = min(max(-K_roll * w(1), -fin_max), fin_max);

    u = [u1; gimbal; fin; fin; fin];
    relight_cmd = double(lit);
end
