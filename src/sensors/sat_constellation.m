function sats = sat_constellation(cfg)
% SAT_CONSTELLATION  A static satellite geometry above the aircraft.
%
% Real GPS satellites orbit, so geometry changes over a flight. Over a
% 400-second mission that change is small, so a fixed geometry is a fair
% simplification - and it keeps the Stage 5 detection results attributable
% to the attack rather than to geometry drift.
%
% Azimuths are spread by the golden angle, which distributes points around
% a circle more evenly than uniform spacing does for small counts.
% Elevations run from the mask angle up to near zenith.

d2r = pi/180;

n = cfg.gnss.n_sats;
r = cfg.gnss.R_earth + cfg.gnss.orbit_alt;

golden = pi * (3 - sqrt(5));
az = mod((0:n-1)' * golden, 2*pi);

u  = ((0:n-1)' + 0.5) / n;
el = (cfg.gnss.mask_angle*d2r) + ...
    (85*d2r - cfg.gnss.mask_angle*d2r) * (1 - cos(u*pi))/2;

sats.az = az;
sats.el = el;
sats.n  = n;

% Unit vectors from the receiver to each satellite, in local NED.
% Down is negative because elevation is measured up from the horizon.
sats.u_ned = [ cos(el).*cos(az), cos(el).*sin(az), -sin(el) ].';

% Slant range, from the law of cosines on the Earth-satellite triangle.
Re = cfg.gnss.R_earth;
sr = -Re*sin(el) + sqrt((Re*sin(el)).^2 + r^2 - Re^2);

sats.range   = sr;
sats.pos_ned = sats.u_ned .* repmat(sr.', 3, 1);

end