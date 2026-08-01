function dop = gnss_geometry(u_ned)
% GNSS_GEOMETRY  Dilution of precision from satellite unit vectors.
%
%   dop = gnss_geometry(u_ned)    u_ned is 3 x n
%
% The geometry matrix has one row per satellite: the negated line-of-sight
% unit vector, plus a 1 for the receiver clock bias, which is unknown and
% must be solved for alongside position. That is why four satellites are
% the minimum for a 3-D fix - three position unknowns plus one clock.
%
%   sigma_position = DOP * sigma_range
%
% DOP is pure geometry. It does not depend on signal strength at all, which
% is why a receiver can report a strong signal and still give a bad fix.

n = size(u_ned, 2);

G = [ -u_ned.', ones(n,1) ];

Q = inv(G.' * G);

dop.G    = G;
dop.Q    = Q;
dop.GDOP = sqrt(trace(Q));                        % geometric (all four)
dop.PDOP = sqrt(Q(1,1) + Q(2,2) + Q(3,3));        % position (3-D)
dop.HDOP = sqrt(Q(1,1) + Q(2,2));                 % horizontal
dop.VDOP = sqrt(Q(3,3));                          % vertical
dop.TDOP = sqrt(Q(4,4));                          % time

end