function atk = attack_init(cfg)
% ATTACK_INIT  Attack state at the start of a run.
%
% Position history is kept because the replay attack needs to know where
% the aircraft was a few seconds ago.

atk.type   = cfg.attack.type;
atk.active = false;
atk.t0     = cfg.attack.t_start;
atk.t1     = cfg.attack.t_end;
atk.offset = [0; 0; 0];
atk.p_hist = [];
atk.t_hist = [];

end