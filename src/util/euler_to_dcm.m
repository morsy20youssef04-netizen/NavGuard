function R_n2b = euler_to_dcm(phi, theta, psi)
% EULER_TO_DCM  Direction cosine matrix from NED frame to body frame.
%
% Standard aerospace 3-2-1 (yaw, then pitch, then roll) sequence.
%   v_body = R_n2b * v_ned
%   v_ned  = R_n2b' * v_body

cph = cos(phi);   sph = sin(phi);
cth = cos(theta); sth = sin(theta);
cps = cos(psi);   sps = sin(psi);

R_n2b = [ ...
    cth*cps,                 cth*sps,                -sth;     ...
    sph*sth*cps - cph*sps,   sph*sth*sps + cph*cps,   sph*cth; ...
    cph*sth*cps + sph*sps,   cph*sth*sps - sph*cps,   cph*cth];

end