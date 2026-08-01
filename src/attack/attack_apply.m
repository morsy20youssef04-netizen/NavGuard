function [meas, atk] = attack_apply(meas, p_true, t, atk, cfg)
% ATTACK_APPLY  Corrupt a GNSS measurement epoch.
%
% Three attacks, three completely different signatures:
%
%   jam    - broadcast noise. C/N0 collapses across every satellite at once
%            and the weakest drop out. Loud and obvious - but note that NIS
%            actually falls, because the surviving measurements are noisier
%            so the filter expects more disagreement.
%
%   replay - rebroadcast a delayed copy of the real signals. The receiver
%            computes a position it held a few seconds ago. C/N0 and
%            satellite count look perfectly normal, but the innovation
%            explodes.
%
%   spoof  - capture the receiver, then pull the fake position away slowly.
%            Between fixes the lie grows by less than the ranging noise, so
%            nothing looks wrong. This is the dangerous one.
%
% All three work by modifying pseudoranges, not by writing a position
% directly. That matters: a real attacker transmits radio signals, and the
% receiver honestly computes a position from dishonest inputs.

atk.active = (t >= atk.t0) && (t <= atk.t1) && ~strcmp(atk.type, 'none');

if ~atk.active
    atk.p_hist(:,end+1) = p_true;
    atk.t_hist(end+1)   = t;
    return
end

te = t - atk.t0;      % elapsed attack time

switch atk.type

    case 'jam'
        % Raising the noise floor lowers C/N0 for every satellite equally.
        drop = cfg.attack.jam_cn0_drop * min(1, te/cfg.attack.jam_ramp);
        meas.cn0   = meas.cn0 - drop;
        meas.sigma = cfg.gnss.sigma_ura * ...
            10.^((cfg.gnss.cn0_zenith - meas.cn0)/20);
        meas.valid = meas.cn0 > cfg.gnss.cn0_track;

    case 'replay'
        % Pseudoranges as they would have been d seconds ago.
        d  = cfg.attack.replay_delay;
        tt = t - d;
        if ~isempty(atk.t_hist) && tt >= atk.t_hist(1)
            p_old = interp1(atk.t_hist.', atk.p_hist.', tt, ...
                'linear', 'extrap').';
            meas.rho = meas.rho + rangediff(meas, p_old, p_true);
        end

    case 'spoof'
        % Ramp in so the takeover itself does not produce a jump, then
        % drift at a rate below the ranging noise per epoch.
        ramp = min(1, te / cfg.attack.spoof_capture);
        dvec = [cfg.attack.spoof_dir(:); 0];
        dvec = dvec / max(norm(dvec), eps);
        dist = ramp * (cfg.attack.spoof_rate*te + ...
            0.5*cfg.attack.spoof_accel*te^2);
        atk.offset = dvec * dist;
        p_fake = p_true + atk.offset;
        meas.rho = meas.rho + rangediff(meas, p_fake, p_true);
end

atk.p_hist(:,end+1) = p_true;
atk.t_hist(end+1)   = t;

end

% ------------------------------------------------------------------------
function dr = rangediff(meas, p_new, p_old)
% Pseudorange change if the receiver were at p_new instead of p_old.
% Computing it this way keeps the attack physically consistent: the fake
% ranges are ones a real receiver at p_new would actually observe.

n  = meas.n;
dr = zeros(n,1);
for i = 1:n
    dr(i) = norm(meas.sat_pos(:,i) - p_new) - norm(meas.sat_pos(:,i) - p_old);
end

end