function dhdx = observation_jacobian(ekf)
%observation_jacobian Calculates observation jacobian

dh1dx1 = 1;
dh1dx2 = 0;

dhdx = [dh1dx1 dh1dx2];

end