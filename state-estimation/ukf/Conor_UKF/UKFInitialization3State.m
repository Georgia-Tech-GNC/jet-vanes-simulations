% Initialization 
x0 = [0;100;-2.5]; % [x,vel,acc]
%x0(10) = 1;
x = x0;

num_states = length(x0);

alpha = 0.001;
beta = 2;
kappa = 0; % 3-num_states

P = 10*eye(3,3); % Initial Covariance

Q = [.1 0 0;
     0 .1 0;
     0 0 .1]; % Process Noise Covariance, play around with it

R = [.01 0  0 
      0 .1  0 
      0  0 .1]; % Measurement Noise Covariance probably needs to change due to sensor fusion

dt = 0.001; % time of epoch
timeStamps = log.loggedData.time(2:end);

hold on

for i = 1:length(timeStamps)+1 % Loop to step multiple times
    correct_state = zeros(3,1);
    correct_state(1) = x0(1) + x0(2)*i*dt + 0.5*x0(3)*(i*dt)^2;
    correct_state(2) = x0(2) + x0(3)*i*dt;
    correct_state(3) = x0(3);

    z = [correct_state(1) + P(1,1)*(2*rand - 1);
        correct_state(2) + P(2,2)*(2*rand - 1); 
        correct_state(3) + P(3,3)*(2*rand - 1)];
 
    [x,P] = ukfStep3State(x,P,Q,R,alpha,beta,kappa,num_states,dt,z);
    
    %z = [correct_state(1) + P(1,1)*(2*rand - 1);
     %   correct_state(2) + P(2,2)*(2*rand - 1); 
      %  correct_state(3) + P(3,3)*(2*rand - 1)];




    % subplot(2,2,1);
    % plot(x(1),dt*i,'r-',x(2),dt*i,'g-',x(3),dt*i,'b-');
    % title('Body Position');
    % legend('X','Y','Z','Location','bestoutside');
    % subplot(2,2,2);
    % plot(x(4),dt*i,'r-',x(5),dt*i,'g-',x(6),dt*i,'b-');
    % title('Body Velocity')
    % legend('X','Y','Z','Location','bestoutside');
    % subplot(2,2,3);
    % plot(x(7),dt*i,'r-',x(8),dt*i,'g-',x(9),dt*i,'b-');
    % title('Angular Velocity')
    % legend('X','Y','Z','Location','bestoutside');
    % subplot(2,2,4);
    % plot(x(10),dt*i,'r-',x(11),dt*i,'g-',x(12),dt*i,'b-',x(13),dt*i,'k-');
    % title('Quaternions')
    % legend('q0','q1','q2','q3','Location','bestoutside');

end
x
P







