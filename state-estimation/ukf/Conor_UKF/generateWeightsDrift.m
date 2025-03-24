% Function to generate the weights and lambda
function[mean_weights,cov_weights,lambda] = generateWeightsDrift(alpha, beta, kappa,num_states)

lambda = (alpha^2)*(num_states+kappa)-num_states;

% Weights calculations and initialization
w_o_m = lambda/(num_states+lambda);

%weight = lambda/(num_states + lambda)

w_o_c = w_o_m+1-(alpha^2)+beta;

w_i_m = 1/(2*(num_states+lambda));
w_i_c = w_i_m;

mean_weights = zeros(2*num_states+1,1);
cov_weights = zeros(2*num_states+1,1);

mean_weights(1) = w_o_m;
mean_weights(2:end) = w_i_m;

cov_weights(1) = w_o_c;
cov_weights(2:end) = w_i_c;

end