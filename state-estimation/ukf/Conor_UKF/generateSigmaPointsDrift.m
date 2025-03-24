% Function to generate the sigma points using Van der Merwe's Scaled Sigma
% Point Algorithm, lambda calculated with alpha, beta, kappa in
% generateWeights()
function[sigmaPoints] = generateSigmaPointsDrift(x,P,num_states,lambda) 

% Offset amount for Sigma Points
squrtTerm = (num_states+lambda)*P;
% matrix_term = eye(num_states,num_states);
% for i = 1:num_states
%     matrix_term(i,i) = squrtTerm(i,i)^0.5;
% end

%cholesky = chol(squrtTerm);

[U_svd,S_svd,V_svd] = svd(squrtTerm); %singular value decomposition
sqrt_S = sqrt(S_svd);
matrix_term = U_svd * sqrt_S * V_svd;
sigmaPoints = zeros(num_states, 2*num_states + 1);
sigmaPoints(:, 1) = x; % first sigma point

for i = 1:num_states
    
    sigmaPoints(:, i+1) = x + matrix_term(:, i);            % Positive offset
    sigmaPoints(:, i+1+num_states) = x - matrix_term(:, i); % Negative offset
    %sigmaPoints(:, i+1) = x + cholesky(:, i);            % Positive offset
    %sigmaPoints(:, i+1+num_states) = x - cholesky(:, i); % Negative offset
end

end
