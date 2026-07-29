function y = sat(x, lim, lim_hi)
% SAT  Symmetric or asymmetric saturation.
%   sat(x, lim)      clamps x to [-|lim|, +|lim|]
%   sat(x, lo, hi)   clamps x to [lo, hi]

if nargin < 3
    lo = -abs(lim);
    hi =  abs(lim);
else
    lo = lim;
    hi = lim_hi;
end

y = min(max(x, lo), hi);

end
