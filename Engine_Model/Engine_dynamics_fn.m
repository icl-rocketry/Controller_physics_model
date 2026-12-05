function [F_thrust_body, tau_thrust_body, Pc, m_dot_ox, m_dot_fuel, valve_states_dot, engine_is_lit] = Engine_dynamics_fn( ...
    throttle, gimbal_angle_y, gimbal_angle_z, r_cg, r_engine, valve_states, Engine_phase, t_relight, has_propellant, P_amb, config)
% Obtains the thrust and torque due to the engine in body axes.
    % Obtain chamber pressure and propellant flows of the engine
    if Engine_phase == 3 && has_propellant
        % Valve angle sets the the chamber pressure and flows
        [~, Pc, m_dot_ox, m_dot_fuel, valve_states_dot, engine_is_lit] = Engine_model_fn(throttle, ...
            valve_states, P_amb, config);
    elseif Engine_phase == 2 && has_propellant
        [~, Pc, m_dot_ox, m_dot_fuel, ~, engine_is_lit] = relight_thrust_model(t_relight, config);
        engine_is_lit = engine_is_lit && valve_states(1) >= config.min_alpha_fuel;
        valve_states_dot = valve_opening_model(config.alpha_relight, valve_states, config);
    else
        Pc = 0; % wont make a difference but change to atmospheric
        m_dot_ox = 0;
        m_dot_fuel = 0;
        valve_states_dot = valve_opening_model(config.alpha_closed, valve_states, config);
        engine_is_lit = false;
    end
    % Thrust from the chamber pressure at the local ambient pressure. Pc and the flows from the
    % tables do not depend on ambient pressure while the throat is choked; the thrust does.
    F_thrust = nozzle_thrust(Pc, P_amb, config);
    
    % get thrust unit vector
    t_hat = [ cos(gimbal_angle_y) * cos(gimbal_angle_z);
              sin(gimbal_angle_z);
             -sin(gimbal_angle_y) * cos(gimbal_angle_z)];

    % Create force and torque vectors created by engine
    F_thrust_body = F_thrust * t_hat;
    tau_thrust_body = cross((r_engine - r_cg), F_thrust_body);
end