% Function to pass the sigma points through the unscented transform,
% converting back to mean and covariance
function[x,P] = unscentedTransform(mean_weights,cov_weights,sigmaPoints)

x = mean_weights.*sigmaPoints;
P = cov_weights.*(sigmaPoints-x).*((sigmaPoints-X)');

end

