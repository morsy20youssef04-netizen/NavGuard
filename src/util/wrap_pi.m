function y = wrap_pi(x)
% WRAP_PI  Wrap an angle to (-pi, pi].

y = mod(x + pi, 2*pi) - pi;
y(y == -pi) = pi;

end