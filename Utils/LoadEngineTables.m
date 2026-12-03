function config = LoadEngineTables(config)
% Adds engine performance splines to config struct
    % Read Engine thrust data
    sweep = sortrows(readtable("thrust_sweep.csv"), "alpha_fuel");
    assert(all(diff(sweep.thrust) > 0), "thrust must increase with valve angle to invert the map");
    
    % Add spline fit data and add it to struct
    config.alpha_fuel_data = spline( ...
        sweep_engine.thrust, sweep_engine.alpha_fuel);
    config.alpha_ox_mapping = spline( ...
        sweep_engine.alpha_fuel, sweep_engine.alpha_ox);
    config.P_c_data = spline( ...
        sweep_engine.alpha_fuel, sweep_engine.P_c);
    config.mdot_data = spline( ...
        sweep_engine.alpha_fuel, sweep_engine.mdot);
    config.thrust_data = spline( ...
        sweep_engine.alpha_fuel, sweep_engine.thrust);
    
    % Get throttle to thrust relationship
    max_thrust = max(sweep_engine.thrust);
    config.throttle_scale = max_thrust;

    % Read relight table
    sweep_relight = readtable("relight_data.csv");

    % Add spline fit data and add it to struct
    time_series = sweep_relight.t;
    config.relight_alpha_data = spline( ...
        time_series, sweep_relight.xv);
    config.relight_alpha_dot_data = spline( ...
        time_series, sweep_relight.xv_dot);
    config.relight_P_c_data = spline( ...
        time_series, sweep_relight.Pc);
    config.relight_mdot_ox_data = spline( ...
        time_series, sweep_relight.mdot_ox);
    config.relight_mdot_fuel_data = spline( ...
        time_series, sweep_relight.mdot_fuel);
    config.relight_thrust_data = spline( ...
        time_series, sweep_relight.T);

    config.min_alpha_fuel = min(sweep.alpha_fuel); % the engine is lit only inside the mapped range
    config.max_alpha_fuel = max(sweep.alpha_fuel);
end