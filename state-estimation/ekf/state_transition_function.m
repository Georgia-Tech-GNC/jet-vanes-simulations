function f = state_transition_function(ekf)
%state_transition_function Calculates next state
%   f1: position x_next(1)
%   f2: velocity x_next(2)

% Main calculation
f1 = ekf.x_n(1) + ekf.x_n(2)*ekf.time_step + 0.5*(ekf.time_step^2)*ekf.accelerometer;
f2 = ekf.x_n(2) + ekf.accelerometer*ekf.time_step;

f = [f1; f2];

end