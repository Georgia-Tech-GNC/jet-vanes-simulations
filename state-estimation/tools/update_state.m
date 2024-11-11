function x_n = update_state(ekf)
%update_state Update current estimated state

% z = ekf.z
% h = ekf.h

x_n = ekf.x_prev + ekf.K_n * (ekf.z - ekf.h);

% x_n

end