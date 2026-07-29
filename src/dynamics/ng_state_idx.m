function ix = ng_state_idx()
% NG_STATE_IDX  Named indices into the truth state vector.
%
%   1  pn   North position              m
%   2  pe   East position               m
%   3  pd   Down position (alt = -pd)   m
%   4  Va   airspeed                    m/s
%   5  psi  heading                     rad
%   6  gam  flight path angle           rad
%   7  phi  bank angle                  rad

ix.pn  = 1;
ix.pe  = 2;
ix.pd  = 3;
ix.Va  = 4;
ix.psi = 5;
ix.gam = 6;
ix.phi = 7;
ix.n   = 7;

end