% Function to complete one step of the UKF, must initialize P,Q,R,x outside
% of function
function[x,P,y_mag] = ukfStep(x,P,Q,R,alpha,beta,kappa,num_states,dt,z,time_elapsed)
    
% Predict Step
    % Get weights and lambda-
    [mean_weights,cov_weights,lambda] = generateWeights(alpha,beta,kappa,num_states);
    
    % Generate sigma points based on estimate
    sigmaPoints = generateSigmaPoints(x,P,num_states,lambda);
    
    % Pass sigma points through process model 
    %dbstop if naninf
    processSigmaPoints = processModel(sigmaPoints,num_states,dt,time_elapsed,x);

    % Use the UT to get the predicted mean and covariance and then add
    % process noise
    [x_,P_] = unscentedTransform(mean_weights,cov_weights,processSigmaPoints,num_states);
    
    %P_
    % P_ = (P_+P_')/2;
    % epsilon = 1e-6; 
    % P_ = P_ + epsilon * eye(size(P));
    %isPositiveDefinite = all(eig(P_)) > 0 & issymmetric(P_)

    P_ = P_+Q;
    
% Update Step
    % Pass sigma points into measurement space
    measurementSigmaPoints = measurementFunction(processSigmaPoints,num_states);

    % Use the UT to get the estimated mean and covariance and then add
    % measurement noise
    [mu,P_z] = unscentedTransform(mean_weights,cov_weights,measurementSigmaPoints,num_states);
    % P_z = (P_z+P_z')/2;
    % epsilon = 1e-6; 
    % P_z = P_z + epsilon * eye(size(P));

    P_z = P_z+R;

    % Compute Residual
    y = computeResidual(mu,z);

    y_mag = norm(y);

   

    %correctionMatrix = .001 * y * y';

    %y = y + correctionMatrix * y;

    % Compute cross covariance
    P_x_z = computeCrossCovariance(cov_weights,processSigmaPoints,measurementSigmaPoints,x_,mu);

    % Compute kalman gain
    K = computeKalmanGain(P_x_z,P_z);

    

    % Get new estimated mean and covariance
    [x,P] = updateWithK(x_,K,y,P_,P_z);

    %correctionFactor = correctionMatrix * y; % add a correction based on residual
    %x = x + correctionFactor; 

    %Use dbstop if warning
end
    
