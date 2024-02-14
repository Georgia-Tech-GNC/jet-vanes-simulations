function f = state_transition_function(ekf)
%state_transition_function Calculates next state
%   Simple 1dof translation rocket model
%   f1: position x_next(1)
%   f2: velocity x_next(2)

% Intermediate values
m = 1.201;
g = 9.8;
T = 30;

% Main calculation
f1 = ekf.x_n(1) + ekf.x_n(2)*ekf.time_step + 0.5*(ekf.time_step^2)*(1/m)*(T-g);
f2 = ekf.x_n(2) + (1/m)*(T-g) * ekf.time_step;

f = [f1; f2];

end