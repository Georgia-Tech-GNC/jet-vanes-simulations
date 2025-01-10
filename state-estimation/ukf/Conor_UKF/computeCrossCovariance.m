% Function to compute cross covariance
function[P_x_z] = computeCrossCovariance(cov_weights,processSigmaPoints,measurementSigmaPoints,x_,mu)

    P_x_z = cov_weights.*(processSigmaPoints-x_).*((measurementSigmaPoints-mu)');

end