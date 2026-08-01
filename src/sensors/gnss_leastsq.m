function fix = gnss_leastsq(meas, x0, cfg)
% cfg is accepted for interface consistency with the rest of the sensor
% chain, and will carry the RAIM threshold parameters in Stage 5.
% GNSS_LEASTSQ  Weighted least-squares position and clock fix.
%
%   fix = gnss_leastsq(meas, x0, cfg)
%
% Solves for [North; East; Down; clock bias] from pseudoranges. The clock
% bias is a fourth unknown because every satellite shares the receiver's
% clock error - which is why four satellites are the minimum for a 3-D fix.
%
% The measurement is nonlinear (a square root), so this is Gauss-Newton:
% guess, linearise, correct, repeat. That linearise-and-correct pattern is
% exactly what the EKF does in the next steps.
%
% Weighting is by 1/sigma^2, so a clean satellite overhead counts for more
% than a noisy one near the horizon.

if nargin < 2 || isempty(x0)
    x0 = [0; 0; 0; 0];
end

sel = meas.valid;
n   = sum(sel);

fix.n_used = n;

if n < 4
    % Not enough satellites for a 3-D fix.
    fix.ok    = false;
    fix.p     = [NaN; NaN; NaN];
    fix.b     = NaN;
    fix.resid = [];
    fix.ssr   = NaN;
    fix.dof   = 0;
    fix.dop   = [];
    fix.iters = 0;
    return
end

sp  = meas.sat_pos(:, sel);
rho = meas.rho(sel);
sig = meas.sigma(sel);

W = diag(1 ./ sig.^2);

% --- Gauss-Newton iteration -------------------------------------------
x = x0;
for it = 1:10
    d = sp - x(1:3);
    r = sqrt(sum(d.^2, 1)).';       % predicted range at the current guess
    u = d ./ r.';                   % line-of-sight unit vectors

    H  = [ -u.', ones(n,1) ];       % same structure as the DOP matrix
    dz = rho - (r + x(4));          % measured minus predicted

    dx = (H.'*W*H) \ (H.'*W*dz);
    x  = x + dx;

    if norm(dx(1:3)) < 1e-6
        break
    end
end

% --- Residuals: the consistency check ---------------------------------
d = sp - x(1:3);
r = sqrt(sum(d.^2, 1)).';
u = d ./ r.';
H = [ -u.', ones(n,1) ];

fix.ok    = true;
fix.p     = x(1:3);
fix.b     = x(4);
fix.resid = rho - (r + x(4));

% Normalised sum of squared residuals. With n satellites and 4 unknowns
% this follows chi-square with (n-4) degrees of freedom when everything is
% behaving. A satellite that is lying will not fit, and this statistic
% rises - which is the basis of RAIM in Stage 5.
fix.ssr   = sum((fix.resid ./ sig).^2);
fix.dof   = n - 4;

fix.iters = it;
fix.H     = H;
fix.W     = W;
fix.dop   = gnss_geometry(u);

end