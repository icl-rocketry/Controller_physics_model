config = make_config();
set_param('physics_model/set IC to x_I', 'InitialCondition', 'config.x0');
set_param('physics_model/set IC to x_add_I', 'InitialCondition', 'config.x_add0');
save_system('physics_model');

for m = ["physics_model", "dynamics", "Engine_Model"]
    load_system(m);
    set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'config.dt');
    save_system(m);
end
set_param('physics_model', 'StopTime', 'config.T');
save_system('physics_model');