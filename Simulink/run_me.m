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

dims = {'Engine_Model','x_add','[20 1]'; 'Engine_Model','u','[6 1]'; 'Engine_Model','r_cg','[3 1]'
        'Engine_Model','Engine_trigger','1'; 'Engine_Model','x','[14 1]'
        'dynamics','x','[14 1]'; 'dynamics','x_add','[20 1]'; 'dynamics','u','[6 1]'
        'dynamics','Engine_trigger','1'; 'dynamics','x_dot','[14 1]'; 'dynamics','x_add_dot','[20 1]'
        'physics_model','u','[6 1]'; 'physics_model','Engine_on','1'};
mdls = unique(dims(:,1), 'stable');
for k = 1:numel(mdls), load_system(mdls{k}); end
for k = 1:size(dims,1)
    blk = [dims{k,1} '/' dims{k,2}];
    set_param(blk, 'PortDimensions', dims{k,3});
    fprintf('%-30s %s\n', blk, get_param(blk, 'PortDimensions'));
end
for k = 1:numel(mdls), save_system(mdls{k}); end

rt = sfroot;
for mdl = {'Engine_Model', 'dynamics'}
    load_system(mdl{1});
    m = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl{1});
    ps = m.find('-isa', 'Stateflow.Data', 'Name', 'config', 'Scope', 'Parameter');
    for j = 1:numel(ps)
        try
            ps(j).Tunable = false;
            fprintf('%-40s Tunable = %d\n', ps(j).Path, ps(j).Tunable);
        catch err
            fprintf('%-40s not changed: %s\n', ps(j).Path, err.message);
        end
    end
    save_system(mdl{1});
end