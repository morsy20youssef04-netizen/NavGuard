function [mission, guid] = mission_manager(x, mission, cfg)
% MISSION_MANAGER  Waypoint sequencing and guidance mode logic.

MODE = ng_mission_modes();
ix   = ng_state_idx();

pos = [x(ix.pn); x(ix.pe)];
psi = x(ix.psi);
Va  = x(ix.Va);

wps = cfg.mission.waypoints;
n   = size(wps, 1);

switch mission.mode

    case MODE.WAYPOINT
        i = mission.wp_idx;
        A = mission.leg_start;
        B = wps(i, 1:2).';

        ab = B - A;
        if norm(ab) < eps
            u_leg = [cos(psi); sin(psi)];
        else
            u_leg = ab / norm(ab);
        end

        within_radius = norm(B - pos) < cfg.guid.accept_rad;
        past_plane    = (pos - B).' * u_leg > 0;

        if within_radius || past_plane
            if i < n
                i = i + 1;
                mission.wp_idx    = i;
                mission.leg_start = B;
                A = B;
                B = wps(i, 1:2).';
            else
                mission.mode      = MODE.LOITER;
                mission.orbit_ctr = loiter_center(pos, psi, cfg);
                mission.complete  = true;
            end
        end

        if mission.mode == MODE.WAYPOINT
            [phi_cmd, track_err] = l1_guidance(pos, psi, Va, A, B, cfg);
            guid.h_cmd  = wps(i, 3);
            guid.wp_idx = i;
        else
            [phi_cmd, track_err] = orbit_guidance(pos, psi, Va, ...
                mission.orbit_ctr, cfg.guid.loiter_rad, cfg.guid.loiter_dir, cfg);
            guid.h_cmd  = wps(n, 3);
            guid.wp_idx = n;
        end
    case MODE.RTH
        % Fly a straight leg back to home, then loiter there. The leg start
        % was captured at the moment the alarm raised, so the aircraft
        % turns from wherever it happened to be.
        H = cfg.mission.home(:);
        d = norm(H - pos);

        if d < cfg.guid.accept_rad + cfg.resp.rth_rad
            mission.mode      = MODE.LOITER;
            mission.orbit_ctr = H;
            [phi_cmd, track_err] = orbit_guidance(pos, psi, Va, ...
                H, cfg.resp.rth_rad, cfg.guid.loiter_dir, cfg);
        else
            [phi_cmd, track_err] = l1_guidance(pos, psi, Va, ...
                mission.leg_start, H, cfg);
        end

        guid.h_cmd  = cfg.resp.rth_alt;
        guid.wp_idx = 0;

    case MODE.LOITER
        [phi_cmd, track_err] = orbit_guidance(pos, psi, Va, ...
            mission.orbit_ctr, cfg.guid.loiter_rad, cfg.guid.loiter_dir, cfg);
        guid.h_cmd  = wps(n, 3);
        guid.wp_idx = n;

    otherwise
        error('mission_manager:badMode', 'Unknown mission mode: %d', mission.mode);
end

guid.phi_cmd   = phi_cmd;
guid.Va_cmd    = cfg.ac.Va_trim;
guid.track_err = track_err;
guid.mode      = mission.mode;

end

% ------------------------------------------------------------------------
function C = loiter_center(pos, psi, cfg)
% Put the orbit centre one radius abeam, so the aircraft joins the circle
% tangentially instead of spiralling out from the middle of its own orbit.

v_hat = [cos(psi); sin(psi)];
right = [-v_hat(2); v_hat(1)];

C = pos + cfg.guid.loiter_dir * cfg.guid.loiter_rad * right;

end