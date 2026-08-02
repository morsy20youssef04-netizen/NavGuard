function fus = fusion_init(cfg)
% FUSION_INIT  State for detector fusion and the alarm state machine.

fus.sm      = zeros(5,1);
fus.conf    = 0;
fus.alarm   = false;
fus.t_above = NaN;
fus.t_below = NaN;
fus.primed  = false;

end