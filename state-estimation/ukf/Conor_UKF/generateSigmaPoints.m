% Function to generate the sigma points using Van der Merwe's Scaled Sigma
% Point Algorithm, lambda calculated with alpha, beta, kappa in
% generateWeights()
function[sigmaPoints] = generateSigmaPoints(x,P,num_states,lambda) 

% Offset amount for Sigma Points
squrtTerm = (num_states+lambda)*P;
cholesky = chol(squrtTerm);

sigmaPoints = zeros(num_states, 2*num_states + 1);
sigmaPoints(:, 1) = x; % first sigma point

for i = 1:num_states
    sigmaPoints(:, i+1) = x + cholesky(:, i);            % Positive offset
    sigmaPoints(:, i+1+num_states) = x - cholesky(:, i); % Negative offset
end

end
