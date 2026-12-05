function [thrust, P_c, mdot_fuel, mdot_ox, Engine_is_lit] = angle2data(alpha, config)
% Maximum operational thrust as recommended by prop team
    % Check valve angle is in valid range otherwise cut engine
    Engine_is_lit = (alpha >= config.min_alpha_fuel) && (alpha <= config.max_alpha_fuel);
    
    % Calculate returns for engine after checking if engine has cut
    if Engine_is_lit
        P_c = pp_eval(config.P_c_data, alpha);
        thrust = pp_eval(config.thrust_data, alpha);
        mdot = pp_eval(config.mdot_data, alpha);
        mdot_fuel = mdot / (1 + config.OF);
        mdot_ox = mdot * config.OF / (config.OF + 1);
    else
        thrust = 0; % will briefly be coldflow when engine cuts but its negligable
        P_c = 0; % should be atmospheric but doesnt make a difference
        mdot_fuel = 0; % m dot values should be cold flow values but need to talk this over
        mdot_ox = 0;
    end
end