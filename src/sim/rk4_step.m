function x_next = rk4_step(deriv_fcn, x, dt)
% RK4_STEP  One classical fourth-order Runge-Kutta step.
%
%   deriv_fcn  a function that takes a state and returns its derivative
%   x          current state
%   dt         time step, s

k1 = deriv_fcn(x);
k2 = deriv_fcn(x + 0.5*dt*k1);
k3 = deriv_fcn(x + 0.5*dt*k2);
k4 = deriv_fcn(x +     dt*k3);

x_next = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);

end