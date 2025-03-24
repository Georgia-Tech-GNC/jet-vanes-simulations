% Function to update the mean and covariance with the kalman gain to get
% new estimates
function[x,P] = updateWithKDrift(x_,K,y,P_,P_z)

    x = x_+K*y;
    P = P_-K*P_z*K';

end