% Function to complete one step of the UKF, must initialize P,Q,R,x outside
% of function
function[x,P] = ukfStep(x,P,Q,R,alpha,beta,kappa,num_states,dt,z)
    
% Predict Step
    % Get weights and lambda
    [mean_weights,cov_weights,lambda] = generateWeights(alpha,beta,kappa);
    
    % Generate sigma points based on estimate
    sigmaPoints = generateSigmaPoints(x,P,num_states,lambda);
    
    % Pass sigma points through process model F
    processSigmaPoints = processModel(sigmaPoints,num_states,dt);

    % Use the UT to get the predicted mean and covariance and then add
    % process noise
    [x_,P_] = unscentedTransform(mean_weights,cov_weights,processSigmaPoints);
    P_ = P_+Q;

% Update Step
    % Generate new sigma points based on prediction
    sigmaPoints = generateSigmaPoints(x_,P_,num_states,lambda);

    % Pass sigma points into measurement space
    measurementSigmaPoints = measurementFunction(sigmaPoints,num_states);

    % Use the UT to get the estimated mean and covariance and then add
    % measurement noise
    [mu,P_z] = unscentedTransform(mean_weights,cov_weights,measurementSigmaPoints);
    P_z = P_z+R;

    % Compute Residual
    y = generateResidual(mu,z);

    % Compute cross covariance
    P_x_z = computeCrossCovariance(cov_weights,processSigmaPoints,measurementSigmaPoints,x_,mu);

    % Compute kalman gain
    K = computeKalmanGain(P_x_z,P_z);

    % Get new estimated mean and covariance
    [x,P] = updateWithK(x_,K,y,P_,P_z);

end
    
