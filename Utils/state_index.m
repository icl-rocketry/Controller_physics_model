function ix = state_index()
    % rigid-body state
    ix.r = (1:3)';
    ix.v = (4:6)';
    ix.q = (7:10)';
    ix.w = (11:13)';
    ix.m = 14;
    ix.nx = 14;

    % auxiliary (truth-model only) state
    ix.gf = reshape(1:12, 4, 3);      % column k holds the four states of grid-fin actuator k
    ix.gf_load_angle = ix.gf(3, :)';  % theta_L of fins 1..3, the actual fin deflections
    ix.gimbal = (13:16)';
    ix.gimbal_angle = [13; 15];       % actual [theta_y; theta_z]
    ix.m_fuel = 17;
    ix.m_ox = 18;
    ix.valve = (19:20)';
    ix.nx_add = 20;
end