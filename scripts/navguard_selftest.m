function navguard_selftest()
% NAVGUARD_SELFTEST  Verification tests for the Stage 1 model.
%
%   >> startup_navguard
%   >> navguard_selftest
%
% These catch the errors that otherwise stay hidden until the EKF is added
% and mysteriously refuses to converge: a sign flip in the specific force
% convention, a transposed DCM, a body-rate transformation that is correct
% only in wings-level flight.

fprintf('\n=== NavGuard self-test ===\n\n');

s = struct('pass', 0, 'fail', 0);

s = t_wrap_pi(s);
s = t_dcm(s);
s = t_level(s);
s = t_load_factor(s);
s = t_turn_rate(s);
s = t_body_rates(s);
s = t_strapdown(s);
s = t_accel_numeric(s);
s = t_rk4_order(s);
s = t_l1_signs(s);
s = t_orbit_trim(s);
s = t_mission(s);

fprintf('\n-------------------------------\n');
fprintf('%d passed, %d failed\n\n', s.pass, s.fail);

if s.fail > 0
    error('navguard_selftest:failed', '%d test(s) failed', s.fail);
end

end

%% ===================== individual tests ===========================

function s = t_wrap_pi(s)
got = wrap_pi([0, pi/2, pi, -pi, 3*pi, -3*pi, 2*pi, 5*pi/2]);
exp = [0, pi/2, pi, pi, pi, pi, 0, pi/2];
s = chk(s, 'wrap_pi maps to (-pi, pi]', max(abs(got-exp)), 1e-12);
end

function s = t_dcm(s)
w = 0;
for phi = [-0.6 0 0.4]
  for th = [-0.3 0 0.25]
    for ps = [-2.5 0 1.9]
      R = euler_to_dcm(phi, th, ps);
      w = max(w, max(max(abs(R*R.' - eye(3)))));
      w = max(w, abs(det(R) - 1));
    end
  end
end
s = chk(s, 'DCM orthonormal, det = +1', w, 1e-12);
end

function s = t_level(s)
cfg = ng_config(); ix = ng_state_idx();
x = uav_init_state(cfg);
u = struct('phi_cmd',0,'gam_cmd',0,'Va_cmd',cfg.ac.Va_trim);
xd = uav_derivatives(x,u,cfg); im = uav_imu_truth(x,xd,cfg);
s = chk(s, 'level: f_b = [0 0 -g]', norm(im.f_b - [0;0;-cfg.env.g]), 1e-10);
s = chk(s, 'level: gyros read zero', norm(im.omega_b), 1e-12);
s = chk(s, 'level: velocity is due North', ...
        norm(xd([ix.pn ix.pe ix.pd]) - [cfg.ac.Va_trim;0;0]), 1e-10);
end

function s = t_load_factor(s)
cfg = ng_config(); ix = ng_state_idx();
wn = 0; wxy = 0;
for phi = [-0.5 -0.2 0.1 0.3 0.55]
  x = uav_init_state(cfg); x(ix.phi) = phi;
  u = struct('phi_cmd',phi,'gam_cmd',0,'Va_cmd',cfg.ac.Va_trim);
  xd = uav_derivatives(x,u,cfg); im = uav_imu_truth(x,xd,cfg);
  wn  = max(wn,  abs(norm(im.f_b) - cfg.env.g/cos(phi)));
  wxy = max(wxy, norm(im.f_b(1:2)));
end
s = chk(s, 'steady turn: |f_b| = g/cos(phi)', wn, 1e-9);
s = chk(s, 'steady turn: no x or y specific force', wxy, 1e-9);
end

function s = t_turn_rate(s)
cfg = ng_config(); ix = ng_state_idx(); w = 0;
for phi = [-0.5 -0.1 0.2 0.6]
  for Va = [15 20 28]
    x = uav_init_state(cfg); x(ix.phi) = phi; x(ix.Va) = Va;
    u = struct('phi_cmd',phi,'gam_cmd',0,'Va_cmd',Va);
    xd = uav_derivatives(x,u,cfg);
    w = max(w, abs(xd(ix.psi) - cfg.env.g*tan(phi)/Va));
  end
end
s = chk(s, 'coordinated turn: psi_dot = g tan(phi)/Va', w, 1e-12);
end

function s = t_body_rates(s)
cfg = ng_config(); ix = ng_state_idx(); w = 0;
for phi = [-0.4 0.25]
  for gam = [-0.2 0.15]
    for Va = [16 24]
      x = uav_init_state(cfg); x(ix.phi)=phi; x(ix.gam)=gam; x(ix.Va)=Va;
      u = struct('phi_cmd',0.3,'gam_cmd',-0.1,'Va_cmd',Va);
      xd = uav_derivatives(x,u,cfg); im = uav_imu_truth(x,xd,cfg);
      th = gam;
      M = [1, sin(phi)*tan(th),  cos(phi)*tan(th); ...
           0, cos(phi),         -sin(phi);         ...
           0, sin(phi)/cos(th),  cos(phi)/cos(th)];
      w = max(w, norm(M*im.omega_b - [xd(ix.phi); xd(ix.gam); xd(ix.psi)]));
    end
  end
end
s = chk(s, 'body rates invert to Euler rates', w, 1e-12);
end

function s = t_strapdown(s)
cfg = ng_config(); ix = ng_state_idx(); w = 0;
for phi = [-0.35 0 0.45]
  for gam = [-0.15 0.2]
    x = uav_init_state(cfg); x(ix.phi)=phi; x(ix.gam)=gam; x(ix.psi)=1.1; x(ix.Va)=25;
    u = struct('phi_cmd',-0.2,'gam_cmd',0.05,'Va_cmd',25);
    xd = uav_derivatives(x,u,cfg); im = uav_imu_truth(x,xd,cfg);
    w = max(w, norm(im.R_n2b.'*im.f_b + [0;0;cfg.env.g] - im.a_ned));
  end
end
s = chk(s, 'strapdown closes: R''f + g = a_ned', w, 1e-12);
end

function s = t_accel_numeric(s)
cfg = ng_config(); cfg.sim.t_end = 60;
log = run_navguard(cfg);
dt = cfg.sim.dt;
v = [log.Va.*cos(log.gam).*cos(log.psi); ...
     log.Va.*cos(log.gam).*sin(log.psi); ...
    -log.Va.*sin(log.gam)];
a_num = (v(:,3:end) - v(:,1:end-2)) / (2*dt);
a_ana = log.a_ned(:,2:end-1);
step = mod((2:size(v,2)-1) - 1, cfg.sim.guid_decim) == 0;
keep = ~step;  keep(1:5) = false;
s = chk(s, 'analytic a_ned matches numerical derivative', ...
        max(max(abs(a_num(:,keep) - a_ana(:,keep)))), 5e-3);
end

function s = t_rk4_order(s)
cfg = ng_config(); cfg.sim.t_end = 40;
cfg.sim.dt = 0.04; cfg.sim.guid_decim = 5;  L1 = run_navguard(cfg);
cfg.sim.dt = 0.02; cfg.sim.guid_decim = 10; L2 = run_navguard(cfg);
cfg.sim.dt = 0.01; cfg.sim.guid_decim = 20; L3 = run_navguard(cfg);
p1 = [L1.north(end); L1.east(end); L1.alt(end)];
p2 = [L2.north(end); L2.east(end); L2.alt(end)];
p3 = [L3.north(end); L3.east(end); L3.alt(end)];
e_c = norm(p1-p3); e_f = norm(p2-p3);
fprintf('    (coarse %.3e m, fine %.3e m)\n', e_c, e_f);
if e_f < 1e-9
    ratio = 16;
else
    ratio = e_c / e_f;
end
s = chk_min(s, 'RK4 converges better than 2nd order', ratio, 4);
end

function s = t_l1_signs(s)
cfg = ng_config(); A = [0;0]; B = [1000;0];
p0 = l1_guidance([500;0], 0, 20, A, B, cfg);
s = chk(s, 'L1: on track and aligned -> zero bank', abs(p0), 1e-12);
pr = l1_guidance([500;60], 0, 20, A, B, cfg);
s = chk_true(s, 'L1: right of track -> left bank', pr < -1e-3);
pl = l1_guidance([500;-60], 0, 20, A, B, cfg);
s = chk_true(s, 'L1: left of track -> right bank', pl > 1e-3);
s = chk(s, 'L1: symmetric about the track', abs(pr+pl), 1e-12);
ph = l1_guidance([500;0], 20*pi/180, 20, A, B, cfg);
s = chk_true(s, 'L1: heading error alone -> correction', ph < -1e-3);
end

function s = t_orbit_trim(s)
cfg = ng_config(); C = [0;0];
R = cfg.guid.loiter_rad; Va = cfg.ac.Va_trim;
[pc, re] = orbit_guidance([R;0], pi/2, Va, C, R, +1, cfg);
pe = atan(Va^2/(cfg.env.g*R));
s = chk(s, 'orbit: zero radial error on the circle', abs(re), 1e-12);
s = chk(s, 'orbit: on-circle command is trim bank', abs(pc-pe), 1e-12);
po = orbit_guidance([R+50;0], pi/2, Va, C, R, +1, cfg);
s = chk_true(s, 'orbit: outside the circle turns in harder', po > pe);
end

function s = t_mission(s)
cfg = ng_config(); log = run_navguard(cfg); MODE = ng_mission_modes();
s = chk_true(s, 'mission reaches the final waypoint', any(log.mode == MODE.LOITER));
leg = log.mode == MODE.WAYPOINT;
s = chk_max(s, 'peak cross-track under 60 m', max(abs(log.track_err(leg))), 60);
e = log.alt - log.h_cmd;
set = true(size(e)); w = round(25/cfg.sim.dt);
for j = find([false, diff(log.h_cmd) ~= 0])
    set(j:min(j+w, numel(e))) = false;
end
set(1:round(20/cfg.sim.dt)) = false;
s = chk_max(s, 'settled altitude error under 0.5 m RMS', sqrt(mean(e(set).^2)), 0.5);
s = chk_max(s, 'climb rate respects the 3 m/s limit', ...
            max(abs(log.Va.*sin(log.gam))), cfg.ac.climb_rate_max + 1e-6);
s = chk_true(s, 'no NaN or Inf in the state', all(all(isfinite(log.x))));
end

%% ===================== assertion helpers ==========================

function s = chk(s, name, err, tol)
s = rep(s, name, err <= tol, sprintf('err %.3e (tol %.1e)', err, tol));
end
function s = chk_max(s, name, val, lim)
s = rep(s, name, val <= lim, sprintf('%.4f <= %.4f', val, lim));
end
function s = chk_min(s, name, val, lim)
s = rep(s, name, val >= lim, sprintf('%.3f >= %.3f', val, lim));
end
function s = chk_true(s, name, cond)
s = rep(s, name, logical(cond), '');
end
function s = rep(s, name, ok, detail)
if ok
    s.pass = s.pass + 1; tag = 'PASS';
else
    s.fail = s.fail + 1; tag = 'FAIL';
end
fprintf('  [%s] %-46s %s\n', tag, name, detail);
end