function[sigmaPoints] = generateSigmaPoints(x,P,num_states,lambda) 

% Offset amount for Sigma Points
squrtTerm = (num_states+lambda)*P;
cholesky = chol(squrtTerm);

sigmaPoints = zeros(num_states, 2*num_states + 1);
sigmaPoints(:, 1) = x; % first sigma point

for i = 1:num_states
    sigmaPoints(:, i+1) = x + cholesky(:, i);            % Positive 
    sigmaPoints(:, i+1+num_states) = x - cholesky(:, i); % Negative 
end

end
