function [alpha_fuel, alpha_ox] = throttle2angle(u, P_amb, config)
% Calculates valve angle targets required to achieve desired throttle
% note that u is unsaturated as engine will cut with valve angle not throttle
    % Obtain commanded thrust from throttle
    thrust_cmd = throttle2thrust(u, config);
    
    % Evaluate splines to obtain valve opening angles
    Pc_cmd = thrust2Pc(thrust_cmd, P_amb, config);
    alpha_fuel = pp_eval(config.alpha_from_Pc, Pc_cmd);
    alpha_ox = pp_eval(config.alpha_ox_mapping, alpha_fuel);
end