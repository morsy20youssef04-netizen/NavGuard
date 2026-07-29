function c = cross2(a, b)
% CROSS2  Scalar cross product of two 2-D vectors in the North-East plane.
%
% c > 0 means b lies to the right of a, with North up and East right.
% Used for signed cross-track error and for the L1 angle eta.

c = a(1)*b(2) - a(2)*b(1);

end