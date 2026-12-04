function config = LoadEngineTables(config)
% Adds engine performance splines to config struct
    % Read Engine thrust data
    sweep = sortrows(readtable("thrust_sweep.csv"), "alpha_fuel");
    sweep.P_c = 1e5 * sweep.P_c; % data gives P_c in bar
    assert(all(diff(sweep.thrust) > 0), "thrust must increase with valve angle to invert the map");
    
    % Add spline fit data and add it to struct
    config.alpha_fuel_data = spline( ...
        sweep.thrust, sweep.alpha_fuel);
    config.alpha_ox_mapping = spline( ...
        sweep.alpha_fuel, sweep.alpha_ox);
    config.P_c_data = spline( ...
        sweep.alpha_fuel, sweep.P_c);
    config.mdot_data = spline( ...
        sweep.alpha_fuel, sweep.mdot);
    config.thrust_data = spline( ...
        sweep.alpha_fuel, sweep.thrust);
    
    % Get throttle to thrust relationship
    [~, ~, P_pad] = standard_atm_function(0, config.h_pad);
    config.throttle_scale = nozzle_thrust(max(sweep.P_c), P_pad, config);
    assert(config.throttle_scale > 0, "no thrust at the pad, check units?");

    config.min_alpha_fuel = min(sweep.alpha_fuel); % the engine is lit only inside the mapped range
    config.max_alpha_fuel = max(sweep.alpha_fuel);

    % valve angle as a function of chamber pressure, for the altitude-aware throttle map
    assert(all(diff(sweep.P_c) > 0), "P_c must increase with valve angle to invert the map");
    config.alpha_from_Pc = spline(sweep.P_c, sweep.alpha_fuel);
    config.min_Pc = min(sweep.P_c);   % Pa
    config.max_Pc = max(sweep.P_c);
end