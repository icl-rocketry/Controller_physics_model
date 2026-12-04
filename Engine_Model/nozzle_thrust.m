function F = nozzle_thrust(Pc, P_amb, config)
% Thrust (N) for chamber pressure Pc at ambient pressure P_amb (Pa): choked throat, isentropic
% expansion, and Summerfield separation where the wall pressure would fall below 0.4*P_amb.
    g = config.gamma;
    Gam = sqrt(g * (2 / (g + 1)) ^ ((g + 1) / (g - 1)));
    F = 0;
    if Pc <= config.Pc_pe_subsonic * P_amb
        return % throat not choked: small thrust, neglected
    end
    p_sep = 0.4 * P_amb; % Summerfield separation pressure
    pe = Pc / config.Pc_pe; % exit pressure with the nozzle flowing full
    if pe >= p_sep % flows full
        F = Gam * config.A_t * Pc * sqrt((2 * g / (g - 1)) * (1 - (pe / Pc) ^ ((g - 1) / g))) ...
            + (pe - P_amb) * config.A_e;
    else % separated where p = 0.4 P_amb
        r = p_sep / Pc;
        s = sqrt((2 * g / (g - 1)) * (1 - r ^ ((g - 1) / g)));
        A_sep = config.A_t * Gam / (r ^ (1 / g) * s);
        F = Gam * config.A_t * Pc * s + (p_sep - P_amb) * A_sep;
    end
    F = config.eta_F * F; % thrust efficiency
end