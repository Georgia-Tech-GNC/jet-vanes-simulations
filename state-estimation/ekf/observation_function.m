function h = observation_function(ekf)
%observation_function Calculates state-to-measurement relation
%   Simple 1dof translation rocket model

h1 = ekf.x_n(1);

h = [h1];

end