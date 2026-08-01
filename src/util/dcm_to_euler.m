function [phi, theta, psi] = dcm_to_euler(R_n2b)
% DCM_TO_EULER  Extract 3-2-1 Euler angles from a NED-to-body DCM.
%
% Inverse of euler_to_dcm. Singular at theta = +/- 90 degrees, which this
% aircraft never approaches - flight path angle is limited to 15 degrees.

theta = asin(-max(-1, min(1, R_n2b(1,3))));
phi   = atan2(R_n2b(2,3), R_n2b(3,3));
psi   = atan2(R_n2b(1,2), R_n2b(1,1));

end