% Initialization 
x0 = zeros(13,1); % [px py pz u v w p q r q0 q1 q2 q3]
x0(10) = 1;

num_states = length(x0);

alpha = 0.01;
beta = 2;
kappa = 3 - num_states;

P = 0.1*eye(x0); % Initial Covariance

Q = [0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0
     0 0 0 0 0 0 0 0 0 0 0 0 0]; % Process Noise Covariance, play around with it

R = [0.01 0 0;
      0 0.1 0;
      0 0  0.1]; % Measurement Noise Covariance

h % measurement function
dt % time of epoch
z % measurement
% Make a fake sensor function




















