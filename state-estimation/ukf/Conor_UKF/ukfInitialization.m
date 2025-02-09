%% 

% Initialization 
x0 = zeros(13,1); % [px py pz u v w p q r q0 q1 q2 q3]
x0(10) = 1;
x0(4) = .001;
x = x0;

num_states = length(x0);

alpha = 0.001;
beta = 2;
kappa = 3-num_states;

P = .01*eye(13,13); % Initial Covariance
% P(10,10) = .01;
% P(11,11) = .01;
% P(12,12) = .01;
% P(13,13) = .01;


Q = [.1 0 0 0 0 0 0 0 0 0 0 0 0
     0 .1 0 0 0 0 0 0 0 0 0 0 0
     0 0 .1 0 0 0 0 0 0 0 0 0 0
     0 0 0 .01 0 0 0 0 0 0 0 0 0
     0 0 0 0 .01 0 0 0 0 0 0 0 0
     0 0 0 0 0 .01 0 0 0 0 0 0 0
     0 0 0 0 0 0 1 0 0 0 0 0 0
     0 0 0 0 0 0 0 1 0 0 0 0 0
     0 0 0 0 0 0 0 0 1 0 0 0 0
     0 0 0 0 0 0 0 0 0 .0001 0 0 0
     0 0 0 0 0 0 0 0 0 0 .0001 0 0
     0 0 0 0 0 0 0 0 0 0 0 .0001 0
     0 0 0 0 0 0 0 0 0 0 0 0 .0001]; % Process Noise Covariance, play around with it
%Q = Q*0.01;


R = [9  0  0  0  0  0  0  0  0
      0 9  0  0  0  0  0  0  0
      0  0 9  0  0  0  0  0  0
      0  0  0 9  0  0  0  0  0
      0  0  0  0 9  0  0  0  0
      0  0  0  0  0 9  0  0  0
      0  0  0  0  0  0  .01  0  0
      0  0  0  0  0  0  0  .01  0
      0  0  0  0  0  0  0  0  .01]; % Measurement Noise Covariance probably needs to change due to sensor fusion


%R = R * 0.1;

dt = 0.01; % time of epoch
% z = [0;0;0;0;0;0];

%generate white noise
% random_noise_1 = randn([1201,3]);
% white_noise_1 = (2*(random_noise_1 - min(random_noise_1(:)))/(max(random_noise_1(:)) - min(random_noise_1(:))) - 1);
% random_noise_2 = randn([1201,3]);
% white_noise_2 = (2*(random_noise_2 - min(random_noise_2(:)))/(max(random_noise_2(:)) - min(random_noise_2(:))) - 1);

timeStamps = log.loggedData.time(1:end);


 simulatedPosition = log.loggedData.posFlat(1:end,:) + randn([1201,3]);
 quat_rotate = [2*(x(10)^2+x(11)^2) - 1, 2*(x(11)*x(12)-x(10)*x(13)), 2*(x(11)*x(13)+x(10)*x(12));
    2*(x(11)*x(12)-x(10)*x(13)), 2*(x(10)^2+x(12)^2) - 1, 2*(x(12)*x(13)-x(10)*x(11));
    2*(x(11)*x(13)-x(10)*x(12)), 2*(x(12)*x(13)+x(10)*x(11)), 2*(x(10)^2+x(13)^2) - 1];
 simulatedVelocity = (diff(simulatedPosition)/dt)*quat_rotate;
 simulatedAngVelocity = log.loggedData.angVel(1:end,:) + randn([1201,3]) * .1;
% noise1 = randn([1201,3]);
% noise2 = randn([1201,3]);
% simulatedPosition = log.loggedData.posFlat(1:end,:) + (2*(noise1 - (min(noise1)/(max(noise1)-min(noise1)))) - 1)*.01;
% simulatedAngVelocity = log.loggedData.angVel(1:end,:) + (2*(noise2 - (min(noise2)/(max(noise2)-min(noise2)))) - 1)*.01;


hold on

data = struct("t",[],"px",[],"py",[],"pz",[],"vx",[],"vy",[],"vz",[],"wx",[],"wy",[],"wz",[],"q0",[],"q1",[],"q2",[],"q3",[]);

for i = 2:length(timeStamps)-1 % Loop to step multiple times
    if i >= 452
        Q(5,5) = .0001;
        %R(5,5) = 1;
    end
    % quat_rotate = [2*(x(10)^2+x(11)^2) - 1, 2*(x(11)*x(12)-x(10)*x(13)), 2*(x(11)*x(13)+x(10)*x(12));
    % 2*(x(11)*x(12)-x(10)*x(13)), 2*(x(10)^2+x(12)^2) - 1, 2*(x(12)*x(13)-x(10)*x(11));
    % 2*(x(11)*x(13)-x(10)*x(12)), 2*(x(12)*x(13)+x(10)*x(11)), 2*(x(10)^2+x(13)^2) - 1];
    % simulatedVelocity = (diff(simulatedPosition)/dt)*quat_rotate;
    i
    time_elapsed = dt*i;
    data.t = [data.t,time_elapsed];
    z = [simulatedPosition(i,1);simulatedPosition(i,2);simulatedPosition(i,3);simulatedVelocity(i,1);simulatedVelocity(i,2);simulatedVelocity(i,3);simulatedAngVelocity(i,1);simulatedAngVelocity(i,2);simulatedAngVelocity(i,3)];
    
    [x,P] = ukfStep(x,P,Q,R,alpha,beta,kappa,num_states,dt,z,time_elapsed);

    data.px = [data.px,x(1)];
    data.py = [data.py,x(2)];
    data.pz = [data.pz,x(3)];
    data.vx = [data.vx,x(4)];
    data.vy = [data.vy,x(5)];
    data.vz = [data.vz,x(6)];
    data.wx = [data.wx,x(7)];
    data.wy = [data.wy,x(8)];
    data.wz = [data.wz,x(9)];
    data.q0 = [data.q0,x(10)];
    data.q1 = [data.q1,x(11)];
    data.q2 = [data.q2,x(12)];
    data.q3 = [data.q3,x(13)];


    

end
real(P)
real(x)
%% px
figure(2)
plot(data.t,data.px(1,:),'r-',log.loggedData.time,log.loggedData.posFlat(:,1),'k-',timeStamps', simulatedPosition(:,1),'b-');
title('Body Position x')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% py
figure(3)
plot(data.t,data.py,'r-',log.loggedData.time,log.loggedData.posFlat(:,2),'k-',timeStamps', simulatedPosition(:,2),'b-');
title('Body Position y')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% pz
figure(4)
plot(data.t,data.pz,'r-',log.loggedData.time,log.loggedData.posFlat(:,3),'k-',timeStamps', simulatedPosition(:,3),'b-');
title('Body Position z')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% u
figure(5)
plot(data.t,data.vx,'r-',log.loggedData.time,log.loggedData.velBody(:,1),'k-',timeStamps', simulatedVelocity(:,1),'b-');
title('Body Velocity u')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% v
figure(6)
plot(data.t,data.vy,'r-',log.loggedData.time,log.loggedData.velBody(:,2),'k-')%,timeStamps', simulatedVelocity(:,2),'b-');
title('Body Velocity v')
legend('UKF','Expected','Location','bestoutside')

%% w
figure(7)
plot(data.t,data.vz,'r-',log.loggedData.time,log.loggedData.velBody(:,3),'k-')%,timeStamps', simulatedVelocity(:,3),'b-');
title('Velocity w')
legend('UKF','Expected','Location','bestoutside')

%% p
figure(8)
plot(data.t,data.wx,'r-',log.loggedData.time,log.loggedData.angVel(:,1),'k-',timeStamps', simulatedAngVelocity(:,1),'b-');
title('Angular Velocity p')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% q
figure(9)
plot(data.t,data.wy,'r-',log.loggedData.time,log.loggedData.angVel(:,2),'k-',timeStamps', simulatedAngVelocity(:,2),'b-');
title('Angular Velocity q')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% r
figure(10)
plot(data.t,data.wz,'r-',log.loggedData.time,log.loggedData.angVel(:,3),'k-',timeStamps', simulatedAngVelocity(:,3),'b-');
title('Angular Velocity r')
legend('UKF','Expected','Sensor','Location','bestoutside')

%% q0
figure(11)
plot(data.t,data.q0,'r-',log.loggedData.time,log.loggedData.q_bf(:,1));
title('q0')
legend('UKF','Expected','Location','bestoutside')

%% q1
figure(12)
plot(data.t,data.q1,'r-',log.loggedData.time,log.loggedData.q_bf(:,2));
title('q1')
legend('UKF','Expected','Location','bestoutside')

%% q2
figure(13)
plot(data.t,data.q2,'r-',log.loggedData.time,log.loggedData.q_bf(:,3));
title('q2')
legend('UKF','Expected','Location','bestoutside')

%% q3
figure(14)
plot(data.t,data.q3,'r-',log.loggedData.time,log.loggedData.q_bf(:,4));
title('q3')
legend('UKF','Expected','Location','bestoutside')

%% Dashboard
figure(15)
subplot(3,2,[1 3 5])
plot3(0,0,0,'o','MarkerSize',10)
hold on
plot3(data.py(2:end-1), data.pz(2:end-1), data.px(2:end-1), 'k-', 'LineWidth', 1.5);
hold on
plot3(data.py(end), data.pz(end), data.px(end), 'rx', 'MarkerSize',10);
grid on
xlabel('py');
ylabel('pz');
zlabel('px');
xlim([-20,20])
ylim([-20,20])
hold off

subplot(3,2,2)
plot(data.t, data.vx, 'r-', data.t, data.vy, 'g-', data.t, data.vz, 'b-');
title('Body Velocity');
legend('u', 'v', 'w', 'Location', 'bestoutside');

subplot(3,2,4)
plot(data.t, data.wx, 'r-', data.t, data.wy, 'g-', data.t, data.wz, 'b-');
title('Quaternions');
legend('p', 'q', 'r', 'Location', 'bestoutside');

subplot(3,2,6)
plot(data.t, data.q0, 'r-', data.t, data.q1, 'g-', data.t, data.q2, 'b-', data.t, data.q3, 'k-');
title('Quaternions');
legend('q0', 'q1', 'q2', 'q3', 'Location', 'bestoutside');






