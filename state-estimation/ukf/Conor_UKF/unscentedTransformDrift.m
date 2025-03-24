% Function to pass the sigma points through the unscented transform,
% converting back to mean and covariance
function[x,P] = unscentedTransformDrift(mean_weights,cov_weights,sigmaPoints,num_states)

x = sigmaPoints*mean_weights;
%sigmaPoint0 = ones(num_states,2*num_states+1);
diff = sigmaPoints-x;
P = (cov_weights'.*diff)*diff';

end

