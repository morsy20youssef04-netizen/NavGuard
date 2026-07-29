function imu = uav_imu_truth(x, xdot, cfg)
% UAV_IMU_TRUTH  Noise-free IMU observables for the current trajectory.
%
% Returns what a perfect strapdown IMU would measure:
%   f_b      specific force in body axes, m/s^2
%   omega_b  angular rate in body axes, rad/s
%
% Computed analytically from the same derivatives the integrator uses, so
% the IMU is consistent with the trajectory by construction.

ix = ng_state_idx();
g  = cfg.env.g;

Va  = x(ix.Va);
psi = x(ix.psi);
gam = x(ix.gam);
phi = x(ix.phi);

Va_dot    = xdot(ix.Va);
psi_dot   = xdot(ix.psi);
gam_dot   = xdot(ix.gam);
phi_dot   = xdot(ix.phi);

% Zero angle of attack: body x-axis lies along the velocity vector,
% so pitch equals flight path angle.
theta     = gam;
theta_dot = gam_dot;

cg = cos(gam);  sg = sin(gam);
cp = cos(psi);  sp = sin(psi);

% --- Inertial acceleration in NED --------------------------------------
a_n = [ ...
    Va_dot*cg*cp + Va*(-sg*gam_dot*cp - cg*sp*psi_dot); ...
    Va_dot*cg*sp + Va*(-sg*gam_dot*sp + cg*cp*psi_dot); ...
    -Va_dot*sg    - Va*  cg*gam_dot];

% --- Specific force: f = a - g, rotated into body axes -----------------
g_ned = [0; 0; g];
R_n2b = euler_to_dcm(phi, theta, psi);
f_b   = R_n2b * (a_n - g_ned);

% --- Body angular rates (what the gyros read) --------------------------
p =  phi_dot                - psi_dot * sin(theta);
q =  theta_dot * cos(phi)   + psi_dot * cos(theta) * sin(phi);
r = -theta_dot * sin(phi)   + psi_dot * cos(theta) * cos(phi);

imu.f_b     = f_b;
imu.omega_b = [p; q; r];
imu.a_ned   = a_n;
imu.euler   = [phi; theta; psi];
imu.R_n2b   = R_n2b;

end