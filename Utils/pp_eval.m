function [y] = pp_eval(S, x)
% Values at x of a spline stored as an array
    n = size(S, 1);
    y = zeros(size(x));
    for i = 1:numel(x)
        lo = 1; hi = n;
        while lo < hi
            mid = floor((lo + hi + 1) / 2);
            if x(i) >= S(mid, 1)
                lo = mid;
            else
                hi = mid - 1;
            end
        end
        s = x(i) - S(lo, 1);
        y(i) = ((S(lo, 2) * s + S(lo, 3)) * s + S(lo, 4)) * s + S(lo, 5);
    end
end