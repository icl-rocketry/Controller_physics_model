function [y_array, t_array, phase_array] = Run_sim(y_I, y_add_I, t_I, config, controller)
y = y_I; y_add = y_add_I; t = t_I;
n = floor((config.T - t_I) / config.dt) + 1;
y_array = zeros(n, 14);
t_array = zeros(n, 1);
phase_array = zeros(n, 1);
y_array(1, :) = y'; t_array(1) = t_I;
engine_mode = struct('phase', config.Start_Phase, 't_start', 0, ...
    'has_relit', config.Start_Phase ~= 1);
phase_array(1) = engine_mode.phase;
last = n;
for step = 2:n
    [u, relight_cmd] = controller(t, y, y_add);
    [~, ~, engine_is_lit] = dynamics_fn(t, y, y_add, u, engine_mode, config);
    engine_mode = engine_phase_logic(engine_mode, t, relight_cmd, engine_is_lit);
    [y, y_add, t] = dynamics_step(t, y, y_add, config.dt, u, engine_mode, config);

    y_array(step, :) = y';
    t_array(step) = t;
    phase_array(step) = engine_mode.phase;
    if y(3) <= 0 % ground contact
        last = step;
        break
    end
end
y_array = y_array(1:last, :); t_array = t_array(1:last); phase_array = phase_array(1:last);
end