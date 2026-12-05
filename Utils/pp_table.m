function [S] = pp_table(pp)
% Stores a scalar spline (pp form) as a plain n by 5 array
    [b, c, ~, order, dim] = unmkpp(pp);
    assert(dim == 1 && order <= 4, "pp_table: must be scalar valued spline of order 4 or less");
    S = [b(1:end-1).', zeros(size(c, 1), 4 - order), c]; % pads lower order splines, dont stores the last break to allow it to extend
end