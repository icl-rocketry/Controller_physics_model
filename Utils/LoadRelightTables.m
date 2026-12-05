function config = LoadRelightTables(config)
% Adds the relight transient (from Generate_relight_curve.m) to config.
% Call after LoadEngineTables (it uses config.P_c_data and the valve limits).
    d = readtable("relight_data.csv");
    % pchip does not overshoot, so flows stay non-negative
    config.relight_Pc_data = pp_table(pchip(d.t, d.Pc));
    config.relight_thrust_data = pp_table(pchip(d.t, d.T));
    config.relight_mdot_fuel_data = pp_table(pchip(d.t, d.mdot_fuel));
    config.relight_mdot_ox_data = pp_table(pchip(d.t, d.mdot_ox));
    config.relight_valve_state_data = pp_table(pchip(d.t, d.xv));
    config.relight_valve_state_derivative_data = pp_table(pchip(d.t, d.xv_dot));
    config.relight_t_end = d.t(end);
    config.Pc_target = 0.99 * d.Pc(end); % lit once Pc is within 1 % of steady state

    % valve angle that holds the relight end pressure (so the valve is open at hand-over)
    a = linspace(config.min_alpha_fuel, config.max_alpha_fuel, 400);
    config.alpha_relight = interp1(pp_eval(config.P_c_data, a), a, ...
        min(max(d.Pc(end), pp_eval(config.P_c_data, a(1))), pp_eval(config.P_c_data, a(end))));
    config.alpha_closed = 0;
end