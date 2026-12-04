function [x_dot, x_add_dot, engine_is_lit, Pc] = dynamics_fn(t, x, x_add, u, engine_mode, config)
% calculates force and torque on the body to get the state derivative of the system
    % Obtain Cg and inertia tensor
    [r_cg, J] = Get_inertia_and_mass(x_add(17), x_add(18), config);
    x_cg = r_cg(1);

    % Ensure quaternions are on the manifold
    q = x(7:10);
    x(7:10) = q / norm(q);
    
    % Initialise additonal state derivative vector
    x_add_dot = zeros(size(x_add));

    % Grid fin actuator model to get state derivative
    % x_add_GF = [theta_m, theta_m_dot, theta_L, theta_L_dot]
    for i = 1:3
        idx = 4 * (i - 1) + (1:4);
        x_add_dot(idx) = GF_actuator_dynamic_fn(x_add(idx), ...
            u(3 + i), 0, config); % hinge moment =0 until solved for
    end

    % Calculate aerodynamic force and torque in body axes
    fin_angles = x_add([3; 7; 11]);
    [F_aero_body, tau_aero_body] = Aerodynamic_forces(x, ...
        fin_angles, x_cg, config);

    % Calculate engine gimbal rate
    % gimbal_state = [alpha_y, alpha_y_dot, alpha_z, alpha_z_dot]
    gimbal_state = x_add(13:16);
    [x_add_dot_gimbal] = Engine_gimbal_dynamics_fn(gimbal_state, ...
        u(2:3), config);
    
    % Calculate force and torque from engine in body axes
    t_relight = max(t - engine_mode.t_start, 0);
    has_propellant = (x_add(17) > 0) && (x_add(18) > 0);
    [~, ~, P_amb] = standard_atm_function(x(3), config.h_pad);
    [F_thrust_body, tau_thrust_body, Pc, m_dot_ox, m_dot_fuel, valve_states_dot, engine_is_lit] = ...
        Engine_dynamics_fn(u(1), x_add(13), x_add(15), r_cg, config.r_engine, ...
        x_add(19:20), engine_mode.phase, t_relight, has_propellant, P_amb, config);

    % Calculates state derivative with forces and torques
    x_dot = Get_state_derivative(x, J, ...
        F_thrust_body + F_aero_body, tau_thrust_body + tau_aero_body, ...
        m_dot_fuel, m_dot_ox, config, config.k_quat);
    
    % construct additional state derivative vector
    x_add_dot(13:16) = x_add_dot_gimbal; 
    x_add_dot(17) = -m_dot_fuel;
    x_add_dot(18) = -m_dot_ox;
    x_add_dot(19:20) = valve_states_dot;
end