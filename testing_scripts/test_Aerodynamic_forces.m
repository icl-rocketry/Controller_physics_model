clear
clc

%% Simulation Setup

position = [0, 0, 3000];
v_inertial = [0, 0, -30];
q = [0, -0.707, 0, 0.707];
w_body = [0, 0, 0];
u_fins = deg2rad([8, 8, 8]); % fin deflections in radians (data are dodgy past 8 degrees)
mass = 85;

state = [position, v_inertial, q, w_body, mass]';

% rocket parameters
% rocket parameters: use the same builder as the simulation, so the test checks the real values
params = make_config();
x_cg = -2.7; % from nose
draw.L_ref = 5;                  % body length, only for the drawing
draw.R_rocket = params.R_rocket;

%find alpha and beta, done in dynamics_fn
R_BI = quat_to_R_BI(q);
v_body = transpose(R_BI) * v_inertial';

%load tables
aerosplinefits = LoadAeroTables();
Tables = struct("aerosplinefits", aerosplinefits);
params.Tables = Tables;

[F, tau] = Aerodynamic_forces(state, u_fins, x_cg, params);

fprintf('\nF   = [%+.2f  %+.2f  %+.2f] N\n',   F(1),   F(2),   F(3));
fprintf('tau = [%+.4f  %+.4f  %+.4f] N·m\n\n', tau(1), tau(2), tau(3));

visualise(F', tau', draw, x_cg, params.x_gridfin);


function visualise(F, tau, params, x_cg, x_gridfin)

    figure('Name', 'Visualisation', 'Color', 'w', 'Position', [100, 100, 900, 500]);
    clf; 

    subplot(1, 4, [1 2 3]); 
    hold on; grid on; axis equal; view(35, 22);
    
    % plot grid fin pos
    scatter3(x_gridfin, 0, 0, 50, 'filled', 'MarkerFaceColor', 'b', 'DisplayName', 'Grid fin pos');

    % to make scale of arrows reasonable
    maxlength = params.L_ref/2;
    scalefactor = maxlength/max(abs([F,tau]));
    
    % forces
    quiver3(x_cg,0,0, F(1)*scalefactor, 0, 0, 0, '-r', 'LineWidth', 1.5, 'DisplayName', 'F_x');
    quiver3(x_cg,0,0, 0, F(2)*scalefactor, 0, 0, '-r', 'LineWidth', 1.5, 'DisplayName', 'F_y');
    quiver3(x_cg,0,0, 0, 0, F(3)*scalefactor, 0, '-r', 'LineWidth', 1.5, 'DisplayName', 'F_z');
    
    % torques
    quiver3(x_cg,0,0, tau(1)*scalefactor, 0, 0, 0, '--b', 'LineWidth', 1.5, 'DisplayName', '\tau_x');
    quiver3(x_cg,0,0, 0, tau(2)*scalefactor, 0, 0, '--b', 'LineWidth', 1.5, 'DisplayName', '\tau_y');
    quiver3(x_cg,0,0, 0, 0, tau(3)*scalefactor, 0, '--b', 'LineWidth', 1.5, 'DisplayName', '\tau_z');
   
    [Yc, Zc, Xc] = cylinder(params.R_rocket, 50); % Generate base cylinder (50 faces for smoothness)
    X_plot = Xc * (-params.L_ref);
    surf(X_plot, Yc, Zc, 'FaceColor', [0.8 0.9 0.9], 'EdgeColor', 'none', ...
        'FaceAlpha', 0.4, 'HandleVisibility', 'off'); % HandleVisibility hides it from the legend

    xlabel('x'); ylabel('y'); zlabel('z');
    title('Forces (Solid Red) and Torques (Dashed Blue)');
    legend('Location', 'bestoutside');
    hold off;

    %plot vector values
    subplot(1, 4, 4);
    axis off;
    
    text_data = sprintf([ ...
        '\\bfForces [N]:\\rm\n', ...
        ' F_x: %10.2f\n', ...
        ' F_y: %10.2f\n', ...
        ' F_z: %10.2f\n\n', ...
        '\\bfTorques [Nm]:\\rm\n', ...
        ' \\tau_x: %10.2f\n', ...
        ' \\tau_y: %10.2f\n', ...
        ' \\tau_z: %10.2f' ...
        ], F(1), F(2), F(3), tau(1), tau(2), tau(3));
       
    text(0, 0.5, text_data, 'FontSize', 12, 'FontName', 'FixedWidth', ...
        'VerticalAlignment', 'middle', 'Interpreter', 'tex');
end