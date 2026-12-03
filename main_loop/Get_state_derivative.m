function [x_dot] = Get_state_derivative(x, J, F_B, tau_B, m_dot_fuel, m_dot_ox, env, k_norm)
% Calculates state derivative vector given resultant forces, torques, mass and inertial moment
    % decompose state vector
    ix = state_index(); % State index collection function
    v = x(ix.v);
    q = x(ix.q);
    w = x(ix.w);
    m = x(ix.m);

    % get rotation matrix
    R_BI = quat_to_R_BI(q);

    % gravitational vector (inertial axes)
    g = [0; 0; -env.g0];
    
    % create and assemble derivative vector in inertial frame
    x_dot = zeros(ix.nx, 1);
    x_dot(1:3) = v;
    x_dot(4:6) = (1 / m) * (R_BI * F_B) + g;
    x_dot(7:10) = Quaternion_derivative(q, w) + k_norm * (1 - q' * q) * q; % quaternion derivative taken in body reference frame.
    x_dot(11:13) = J \ (tau_B - cross(w, J * w));
    x_dot(14) = -(m_dot_fuel + m_dot_ox);
end