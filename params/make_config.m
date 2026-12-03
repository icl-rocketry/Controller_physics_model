function config = make_config()
% Builds the config struct read by the dynamics model. PLACEHOLDER values are not measured.
    % environment
    config.g0 = 9.80665;                 % m/s^2
    config.h_pad = 0;                    % pad altitude above sea level (m)          PLACEHOLDER
    config.wind_I = [0; 0; 0];           % steady wind, inertial axes (m/s)
    config.k_quat = 10;                  % quaternion norm-stabilisation gain (1/s)

    % geometry and mass (structural frame: origin at the nose tip, x towards the nose)
    config.R_rocket = 0.1;               % body radius (m)
    config.m_dry = 60;                   % kg                                         PLACEHOLDER
    config.r_dry = [-2.6; 0; 0];         % dry CoM (m)                                PLACEHOLDER
    config.J_dry = diag([0.6, 120, 120]);% about the dry CoM (kg m^2)                 PLACEHOLDER
    config.m_fuel0 = 10;  config.L0_f = 0.50;  config.R_f = 0.09;  config.Base_f = -3.3;   % PLACEHOLDER
    config.m_ox0 = 14;    config.L0_ox = 0.70; config.R_ox = 0.09; config.Base_ox = -2.5;  % PLACEHOLDER

    % aerodynamics
    % B0000.xlsx is RETALT1 data (6 m diameter). Reusing it for Horatio scales it in calibers:
    % S_ref and L_ref from Horatio's diameter. The geometries differ, so this is a placeholder.
    config.S_ref = pi * config.R_rocket^2;   % reference area (m^2)                   PLACEHOLDER
    config.L_ref = 2 * config.R_rocket;  % reference length = diameter (was 5)     PLACEHOLDER
    config.x_gridfin = -1.2;             % fin hinge station (m)
    config.S_ref_GF = 0.012;             % honeycomb data reference area (m^2)
    config.chord_gridfins = 0.03;        % lattice depth (m)
    config.span_gridfins = 0.10;         % radial span of a fin (m)                   PLACEHOLDER
    config.Tables.aerosplinefits = LoadAeroTables();
    config.Tables.CN_sign = -1;          % table CN -> positive along the cross-flow  CONFIRM
    config.Tables.Cmq_body = 0;          % body damping derivative (per rad)          PLACEHOLDER

    % engine
    config.OF = 1.4;
    % nozzle (values from Generate_relight_curve.m); exit Mach and pressure ratios follow from Ae/At
    config.gamma = 1.2;
    config.A_t = 1520.53e-6;  config.A_e = 6463.92e-6;     % throat and exit areas (m^2)
    AR = @(M) (1 ./ M) .* ((2 / (config.gamma + 1)) * (1 + ((config.gamma - 1) / 2) * M .^ 2)) ...
        .^ ((config.gamma + 1) / (2 * (config.gamma - 1)));
    p_ratio = @(M) (1 + ((config.gamma - 1) / 2) * M ^ 2) ^ (config.gamma / (config.gamma - 1));
    config.Pc_pe = p_ratio(fzero(@(M) AR(M) - config.A_e / config.A_t, [1.01 5]));             % full nozzle
    config.Pc_pe_subsonic = p_ratio(fzero(@(M) AR(M) - config.A_e / config.A_t, [0.01 0.99])); % first critical
    config.r_engine = [-4.8; 0; 0];      % gimbal pivot (m)                           PLACEHOLDER
    config.valve_angular_vel = 30;       % rad/s                                      PLACEHOLDER
    config.valve_damping = 1.0;
    config.max_slew_rate = 200;          % deg/s                                      PLACEHOLDER
    config = LoadEngineTables(config);   % needs thrust_sweep.csv (not in the repository)
    config = LoadRelightTables(config);

    % engine gimbal
    config.gimbal_wn = 20;               % rad/s                                      PLACEHOLDER
    config.gimbal_zeta = 0.7;
    config.gimbal_max_angle = deg2rad(8);                                          % PLACEHOLDER
    config.gimbal_max_rate = deg2rad(60);                                          % PLACEHOLDER
    config.gimbal_max_accel = deg2rad(30);   % from the old comment "30 deg/s^2"       CHECK

    % grid-fin actuators
    config.Im = 2e-6;  config.IL = 5e-4;  config.gear_ratio = 100;                 % PLACEHOLDER
    config.Cm = 1e-5;  config.CL = 1e-3;                                           % PLACEHOLDER
    config.torsional_gear_stiffness = 50;  config.gear_damping_coeff = 0.05;       % PLACEHOLDER
    config.dead_zone = deg2rad(1);                                                 % PLACEHOLDER
    config.Kp = 5;  config.Kd = 0.05;  config.Vmax = 12;                           % PLACEHOLDER
    config.tau_stall = 0.05;  config.omega_no_load = 600;  config.tau_max = 0.05;  % PLACEHOLDER

    % simulation and initial state (x_add layout: fins 1:12, gimbal 13:16, fuel 17, ox 18, valve 19:20)
    config.dt = 5e-4;   config.T = 60;   config.Start_Phase = 1;
    config.x0 = [0; 0; 3000;  0; 0; -30;  0; -sqrt(0.5); 0; sqrt(0.5);  0; 0; 0; ...
                 config.m_dry + config.m_fuel0 + config.m_ox0];
    config.x_add0 = [zeros(16, 1); config.m_fuel0; config.m_ox0; config.alpha_closed; 0];
end