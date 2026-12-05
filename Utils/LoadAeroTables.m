function [aerosplinefits] = LoadAeroTables()
% Creates spline fits through data tables to make them C1 continuous
    % ROCKET
    static_table_raw = readtable("B0000.xlsx", "VariableNamingRule", "preserve");

    % array definitions

    % static coefficients, read by column name
    M_static = static_table_raw.("MACH");
    alpha_static = static_table_raw.("ALPHA DSC");
    CA_static = static_table_raw.("CA");
    CN_static = static_table_raw.("CN");
    CMy_static = static_table_raw.("CMy");

    % static splines
    M_lo = min(M_static); M_span = max(M_static) - M_lo;
    a_lo = min(alpha_static); a_span = max(alpha_static) - a_lo;
    x = [(M_static - M_lo) / M_span, (alpha_static - a_lo) / a_span];
    CA_static_spline = tpaps(x', CA_static', 0.8);
    CN_static_spline = tpaps(x', CN_static', 0.8);
    CMy_static_spline = tpaps(x', CMy_static', 0.8);

    % resample onto a regular grid so the run-time lookup is interp2 (works in Simulink)
    mach_grid = 0.4:0.05:4.0;
    alpha_grid = 0:0.25:10; % descent incidence, deg
    [AA, MM] = meshgrid(alpha_grid, mach_grid); % rows: Mach, columns: alpha
    Xg = [(MM(:)' - M_lo) / M_span; (AA(:)' - a_lo) / a_span];
    CA_grid = reshape(fnval(CA_static_spline, Xg), size(MM));
    CN_grid = reshape(fnval(CN_static_spline, Xg), size(MM));
    CMy_grid = reshape(fnval(CMy_static_spline, Xg), size(MM));

    % gridfin tables
    CL_alpha_table = readmatrix("honeycomb-clalpha.xlsx");
    CD_alpha_table = readmatrix("honeycomb-cdalpha.xlsx");

    % keep only the first run of increasing alpha (the CL file has 4 stray rows at the end)
    k = find(diff(CL_alpha_table(:,1)) <= 0, 1);
    if ~isempty(k), CL_alpha_table = CL_alpha_table(1:k, :); end

    % a symmetric fin has CL(0) = 0: remove the offset in the digitised data (and check the source)
    CL0 = interp1(CL_alpha_table(:,1), CL_alpha_table(:,2), 0, 'linear', 'extrap');
    CL_alpha_table(:,2) = CL_alpha_table(:,2) - CL0;
    
    % isolate alpha > 0 to allow mirroring
    CL_positive = CL_alpha_table(CL_alpha_table(:,1) > 0, :);
    CD_positive = CD_alpha_table(CD_alpha_table(:,1) > 0, :);

    % mirror: lift is odd, drag is even; alpha = 0 appears once
    CD0 = interp1(CD_alpha_table(:,1), CD_alpha_table(:,2), 0, 'linear', 'extrap');
    Clalphaextended = [-flip(CL_positive(:,1)); 0; CL_positive(:,1)];
    Cdalphaextended = [-flip(CD_positive(:,1)); 0; CD_positive(:,1)];
    Clextended = [-flip(CL_positive(:,2)); 0; CL_positive(:,2)];
    Cdextended = [flip(CD_positive(:,2)); CD0; CD_positive(:,2)];
    
    % create spline fits through data
    CLfit_spline = pp_table(spline(Clalphaextended, Clextended));
    CDfit_spline = pp_table(spline(Cdalphaextended, Cdextended));

    % create struct of plain numeric tables and pp-forms (Simulink-compatible)
    aerosplinefits = struct("mach", mach_grid(:), ...
        "alpha_deg", alpha_grid(:), ...
        "CA_static", CA_grid, ...
        "CN_static", CN_grid, ...
        "CM_pitch_static", CMy_grid, ...
        "CLfit", CLfit_spline, ...
        "CDfit", CDfit_spline);
end