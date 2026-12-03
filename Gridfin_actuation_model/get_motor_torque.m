function [tau_m] = get_motor_torque(theta_m, theta_dot_m, theta_cmd, system_config)
% Calculates the motor output torque
    % internal PD loop on the motor encoder, the fin command is scaled by the gear ratio
    e = system_config.gear_ratio * theta_cmd - theta_m;
    Vcmd = system_config.Kp * e - system_config.Kd * theta_dot_m;
    Vcmd = max(-system_config.Vmax, min(system_config.Vmax, Vcmd));

    % DC motor torque speed line at voltage Vcmd
    tau_m = system_config.tau_stall * (Vcmd / system_config.Vmax - theta_dot_m / system_config.omega_no_load);
    tau_m = max(-system_config.tau_max, min(system_config.tau_max, tau_m));
end