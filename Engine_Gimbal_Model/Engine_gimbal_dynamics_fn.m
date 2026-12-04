function [actuator_state_dot] = Engine_gimbal_dynamics_fn(actuator_state, u, system_config) % act_state = [thetay, thetay_dot, thetaz, thetaz_dot]
% Gets rate of change of state from current state given an input signal for engine gimbal
    % Second-order servo per axis: natural frequency, damping, rate and acceleration limits
    wn = system_config.gimbal_wn;
    zeta = system_config.gimbal_zeta;
    max_rate = system_config.gimbal_max_rate;
    max_accel = system_config.gimbal_max_accel;

    % Get commanded gimble angle
    uy = min(max(u(1), -system_config.gimbal_max_angle), system_config.gimbal_max_angle);
    uz = min(max(u(2), -system_config.gimbal_max_angle), system_config.gimbal_max_angle);

    % Get current gimble angle
    theta_y = actuator_state(1);
    theta_z = actuator_state(3);
    
    % theta_ddot = wn^2 (cmd - theta) - 2 zeta wn theta_dot, with acceleration and rate limits
    rates = actuator_state([2; 4]);
    acc = wn^2 * ([uy; uz] - [theta_y; theta_z]) - 2 * zeta * wn * rates;
    acc = min(max(acc, -max_accel), max_accel);
    acc((rates >= max_rate & acc > 0) | (rates <= -max_rate & acc < 0)) = 0; % rate limit

    % mechanical end stops at +-gimbal_max_angle. a stiff, damped spring that acts only past the stop
    lim = system_config.gimbal_max_angle;
    theta = [theta_y; theta_z];
    over = theta - min(max(theta, -lim), lim); % how far past the stop (0 inside the travel)
    w_stop = 2 * pi * 50; % stop stiffness, as a natural frequency (rad/s)
    acc = acc - (over ~= 0) .* (w_stop^2 * over + 2 * 0.7 * w_stop * rates);

    % Get new actuation state derivative
    actuator_state_dot = [actuator_state(2); acc(1); actuator_state(4); acc(2)];
end