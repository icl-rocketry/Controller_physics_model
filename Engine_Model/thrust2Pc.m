function Pc = thrust2Pc(T_cmd, P_amb, config)
% Chamber pressure (Pa) at which nozzle_thrust gives the thrust T_cmd (N) at ambient
% pressure P_amb (Pa). Inside the table's pressure range nozzle_thrust increases
% monotonically with Pc once the throat is choked, so bisection always converges.
% Outside the range the result is extrapolated linearly, so an out-of-range command
% still drives the valve outside its mapped range and the engine cuts (angle2data).
    lo = max(config.min_Pc, 1.0001 * config.Pc_pe_subsonic * P_amb);   % choked
    hi = config.max_Pc;
    T_lo = nozzle_thrust(lo, P_amb, config);
    T_hi = nozzle_thrust(hi, P_amb, config);
    if T_cmd < T_lo                    % below the range: extrapolate from the low end
        dP = 1e-3 * lo;
        Pc = lo + (T_cmd - T_lo) * dP / (nozzle_thrust(lo + dP, P_amb, config) - T_lo);
        return
    elseif T_cmd > T_hi                % above the range: extrapolate from the high end
        dP = 1e-3 * hi;
        Pc = hi + (T_cmd - T_hi) * dP / (T_hi - nozzle_thrust(hi - dP, P_amb, config));
        return
    end
    for k = 1:40                       % each halving divides the bracket by 2
        mid = 0.5 * (lo + hi);
        if nozzle_thrust(mid, P_amb, config) < T_cmd
            lo = mid;
        else
            hi = mid;
        end
    end
    Pc = 0.5 * (lo + hi);
end