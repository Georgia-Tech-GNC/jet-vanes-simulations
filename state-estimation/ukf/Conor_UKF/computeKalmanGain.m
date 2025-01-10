% Function to compute kalman gain
function[K] = computeKalmanGain(P_x_z,P)

    K = P_x_z.*inv(P);

end