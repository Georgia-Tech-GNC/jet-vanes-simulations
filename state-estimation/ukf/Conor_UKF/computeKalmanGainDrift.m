% Function to compute kalman gain
function[K] = computeKalmanGainDrift(P_x_z,P)

    K = P_x_z/P;

end