function engine_mode = engine_phase_logic(engine_mode, t, relight_cmd, engine_is_lit)
% Discrete engine phase update.
% engine_mode.phase: 1 off, 2 relight transient, 3 running
% engine_mode.t_start: time the relight began (s)
% engine_mode.has_relit: true once the single allowed relight has been used
    switch engine_mode.phase
        case 1
            if relight_cmd && ~engine_mode.has_relit
                engine_mode.phase = 2;
                engine_mode.t_start = t;
                engine_mode.has_relit = true;
            end
        case 2
            if engine_is_lit
                engine_mode.phase = 3;
            end
        case 3
            if ~engine_is_lit
                engine_mode.phase = 1;       % flame-out: valve outside the mapped range, or no propellant
            end
    end
end