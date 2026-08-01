function x_est = ekf_to_state(ekf, cfg)
% EKF_TO_STATE  Convert the filter's navigation solution into the state
% vector format the controllers expect (see ng_state_idx).
%
% Heading and flight path angle come from the velocity vector rather than
% from attitude. With no wind those agree, and velocity is far better
% observed by GPS than attitude is. In wind they would differ - that is the
% distinction between heading, where the nose points, and course, where the
% aircraft is actually going.

ix = ng_state_idx();

x_est = zeros(ix.n, 1);

x_est(ix.pn) = ekf.p(1);
x_est(ix.pe) = ekf.p(2);
x_est(ix.pd) = ekf.p(3);

Va = norm(ekf.v);
x_est(ix.Va)  = max(Va, cfg.ac.Va_min);
x_est(ix.psi) = atan2(ekf.v(2), ekf.v(1));
x_est(ix.gam) = asin(max(-1, min(1, -ekf.v(3) / max(Va, 1e-6))));

[phi, ~, ~]   = dcm_to_euler(ekf.R_n2b);
x_est(ix.phi) = phi;

end