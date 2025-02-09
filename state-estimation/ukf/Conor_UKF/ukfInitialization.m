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


R = [9  0  0  0  0  0  0  0  0
      0 9  0  0  0  0  0  0  0
      0  0 9  0  0  0  0  0  0
      0  0  0 9  0  0  0  0  0
      0  0  0  0 9  0  0  0  0
      0  0  0  0  0 9  0  0  0
      0  0  0  0  0  0  .01  0  0
      0  0  0  0  0  0  0  .01  0
      0  0  0  0  0  0  0  0  .01]; % Measurement Noise Covariance probably needs to change due to sensor fusion


dt = 0.01; % time of epoch


timeStamps = log.loggedData.time(1:end);


 simulatedPosition = log.loggedData.posFlat(1:end,:) + randn([1201,3]);
 quat_rotate = [2*(x(10)^2+x(11)^2) - 1, 2*(x(11)*x(12)-x(10)*x(13)), 2*(x(11)*x(13)+x(10)*x(12));
    2*(x(11)*x(12)-x(10)*x(13)), 2*(x(10)^2+x(12)^2) - 1, 2*(x(12)*x(13)-x(10)*x(11));
    2*(x(11)*x(13)-x(10)*x(12)), 2*(x(12)*x(13)+x(10)*x(11)), 2*(x(10)^2+x(13)^2) - 1];
 simulatedVelocity = (diff(simulatedPosition)/dt)*quat_rotate;
 simulatedVelocity(end+1,:) = simulatedVelocity(end,:);
 simulatedAngVelocity = log.loggedData.angVel(1:end,:) + randn([1201,3]) * .1;


data = struct("t",[0],"px",[0],"py",[0],"pz",[0],"vx",[0],"vy",[0],"vz",[0],"wx",[0],"wy",[0],"wz",[0],"q0",[0],"q1",[0],"q2",[0],"q3",[0]);

for i = 2:length(timeStamps) % Loop to step multiple times

    if i >= 452
        Q(5,5) = .0001;
        %R(5,5) = 1;
    end
    
    time_elapsed = dt*i;
    data.t = [data.t,timeStamps(i)];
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






