function [thrust, Pc, m_dot_ox, m_dot_fuel, valve_state, engine_is_lit] = relight_thrust_model(t_relight, config)
% calculates the output thrust of the engine during relight phase
    % Get relight data from curve
    t_relight = min(max(t_relight, 0), config.relight_t_end);
    Pc = pp_eval(config.relight_Pc_data, t_relight);
    thrust = pp_eval(config.relight_thrust_data, t_relight);
    m_dot_ox = pp_eval(config.relight_mdot_ox_data, t_relight);
    m_dot_fuel = pp_eval(config.relight_mdot_fuel_data, t_relight);
    alpha = pp_eval(config.relight_valve_state_data, t_relight);
    alpha_dot = pp_eval(config.relight_valve_state_derivative_data, t_relight);

    % Construct valve state
    valve_state = [alpha; alpha_dot];
    
    % Check if relight has been achieved
    if Pc >= config.Pc_target
        engine_is_lit = true;
    else
        engine_is_lit = false;
    end
end