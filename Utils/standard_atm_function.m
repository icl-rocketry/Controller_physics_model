function [rho, T, P, a] = standard_atm_function(altitude, h_pad)
% Uses standard atmospheric relation to calculate the density of air at the current altitude

    % constants from literature
    g = 9.80665;
    lambda = -0.0065;
    P0 = 101325;
    T0 = 288.15;
    R = 287.05;
    gamma = 1.4;
    
    % using relations to obtain density, pressure and temperature
    h = min(max(altitude + h_pad, -500), 11000); % clamp to troposphere
    T = T0 + lambda * h;
    P = P0 * (T / T0) ^ (-g / (R * lambda));
    rho = P / (R * T);
    a = sqrt(gamma * R * T);
end