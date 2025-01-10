% Initialization 
x0 = zeros(13,1); % [px py pz u v w p q r q0 q1 q2 q3]
x0(10) = 1;
x = x0;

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
      0 0  0.1]; % Measurement Noise Covariance probably needs to change due to sensor fusion

h % measurement function
dt % time of epoch
z % measurement
% Make a fake sensor function


hold on

for i = 1:1000 % Loop to step multiple times
    [x,P] = ukfStep(x,P,Q,R,alpha,beta,kappa,num_states,dt,z);



    subplot(2,2,1);
    plot(x(1),dt*i,'r-',x(2),dt*i,'g-',x(3),dt*i,'b-');
    title('Body Position');
    legend('X','Y','Z','Location','bestoutside');
    subplot(2,2,2);
    plot(x(4),dt*i,'r-',x(5),dt*i,'g-',x(6),dt*i,'b-');
    title('Body Velocity')
    legend('X','Y','Z','Location','bestoutside');
    subplot(2,2,3);
    plot(x(7),dt*i,'r-',x(8),dt*i,'g-',x(9),dt*i,'b-');
    title('Angular Velocity')
    legend('X','Y','Z','Location','bestoutside');
    subplot(2,2,4);
    plot(x(10),dt*i,'r-',x(11),dt*i,'g-',x(12),dt*i,'b-',x(13),dt*i,'k-');
    title('Quaternions')
    legend('q0','q1','q2','q3','Location','bestoutside');


    covariance












