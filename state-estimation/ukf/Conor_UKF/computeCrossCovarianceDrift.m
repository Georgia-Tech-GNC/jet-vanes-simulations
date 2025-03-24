% Function to compute cross covariance
function[P_x_z] = computeCrossCovarianceDrift(cov_weights,processSigmaPoints,measurementSigmaPoints,x_,mu)

    diff_Process = processSigmaPoints-x_;
    diff_Meas = measurementSigmaPoints-mu;
    P_x_z = (cov_weights'.*diff_Process)*diff_Meas';

end