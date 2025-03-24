% Function to complete one step of the UKF, must initialize P,Q,R,x outside
% of function
function[x,P,y_mag,y] = ukfStepDrift(x,P,Q,R,alpha,beta,kappa,num_states,dt,z,time_elapsed)
    
% Predict Step
    % Get weights and lambda-
    [mean_weights,cov_weights,lambda] = generateWeightsDrift(alpha,beta,kappa,num_states);
    
    % Generate sigma points based on estimate
    sigmaPoints = generateSigmaPointsDrift(x,P,num_states,lambda);
    
    % Pass sigma points through process model 
    %dbstop if naninf
    processSigmaPoints = processModelDrift(sigmaPoints,num_states,dt,time_elapsed,x);

    % Use the UT to get the predicted mean and covariance and then add
    % process noise
    [x_,P_] = unscentedTransformDrift(mean_weights,cov_weights,processSigmaPoints,num_states);

    %prediction = x_
    
    %P_
    % P_ = (P_+P_')/2;
    % epsilon = 1e-6; 
    % P_ = P_ + epsilon * eye(size(P));
    %isPositiveDefinite = all(eig(P_)) > 0 & issymmetric(P_)

    P_ = P_+Q;
    
% Update Step
    % Pass sigma points into measurement space
    measurementSigmaPoints = measurementFunctionDrift(processSigmaPoints,num_states);

    % Use the UT to get the estimated mean and covariance and then add
    % measurement noise
    [mu,P_z] = unscentedTransformDrift(mean_weights,cov_weights,measurementSigmaPoints,num_states);
    % P_z = (P_z+P_z')/2;
    % epsilon = 1e-6; 
    % P_z = P_z + epsilon * eye(size(P));

    P_z = P_z+R;

    % Compute Residual
    y = computeResidualDrift(mu,z);

    y_mag = norm(y);

    % Compute cross covariance
    P_x_z = computeCrossCovarianceDrift(cov_weights,processSigmaPoints,measurementSigmaPoints,x_,mu);

    % Compute kalman gain
    K = computeKalmanGainDrift(P_x_z,P_z);


    % initialize correctionMatrix based on K
    correctionMatrix = K + 0;
    correctionMatrix(1,1) = correctionMatrix(1,1) * 50;
    correctionMatrix(2,2) = correctionMatrix(2,2) * .5;
    correctionMatrix(4,4) = correctionMatrix(4,4) * .001;
    correctionMatrix(5,5) = correctionMatrix(5,5) * .001;
    correctionMatrix(6,6) = correctionMatrix(7,7) * .001;
    correctionMatrix(7,7) = correctionMatrix(7,7) * .0001;
    correctionMatrix(8,8) = correctionMatrix(8,8) * .0001;
    correctionMatrix(9,9) = correctionMatrix(9,9) * .0001;
    % correctionMatrix(10,10) = 0; % don't touch quaternions
    % correctionMatrix(11,11) = 0;
    % correctionmatrix(12,12) = 0;
    % correctionMatrix(13,13) = 0;
    % correctionMatrix(14,14) = 0; % don't touch drift
    

    % Get new estimated mean and covariance
    [x,P] = updateWithKDrift(x_,K,y,P_,P_z);
    correctionFactor = correctionMatrix * y; % add a correction based on residual
    %x = x + correctionFactor; 
    

end
    
