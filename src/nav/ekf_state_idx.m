function ie = ekf_state_idx()
% EKF_STATE_IDX  Named indices into the 15-state error vector.
%
%   1:3    dp   position error, NED          m
%   4:6    dv   velocity error, NED          m/s
%   7:9    dth  attitude error               rad
%  10:12   ba   accelerometer bias           m/s^2
%  13:15   bg   gyroscope bias               rad/s
%
% This is an error-state (indirect) filter: the strapdown mechanization
% integrates the IMU at full rate outside the filter, and the EKF estimates
% only the errors in that solution.
%
% Why: the errors are small and slowly varying, so linearising around zero
% is valid in a way linearising the full state would not be. And attitude
% error is a small rotation, representable as an unconstrained 3-vector -
% no quaternion norm constraint, no Euler singularity.

ie.dp  = 1:3;
ie.dv  = 4:6;
ie.dth = 7:9;
ie.ba  = 10:12;
ie.bg  = 13:15;
ie.n   = 15;

end