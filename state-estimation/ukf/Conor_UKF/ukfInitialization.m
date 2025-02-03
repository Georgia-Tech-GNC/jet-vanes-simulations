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

R = [.1  0  0  0  0  0  0  0  0
      0 .1  0  0  0  0  0  0  0
      0  0 .1  0  0  0  0  0  0
      0  0  0 .5  0  0  0  0  0
      0  0  0  0 .5  0  0  0  0
      0  0  0  0  0 .5  0  0  0
      0  0  0  0  0  0  .01  0  0
      0  0  0  0  0  0  0  .01  0
      0  0  0  0  0  0  0  0  .01]; % Measurement Noise Covariance probably needs to change due to sensor fusion
%R = R * 0.1;

dt = 0.01; % time of epoch
% z = [0;0;0;0;0;0];

timeStamps = log.loggedData.time(1:end);
 simulatedPosition = log.loggedData.posFlat(1:end,:) + randn([1201,3])*.01;
 simulatedAngVelocity = log.loggedData.angVel(1:end,:) + randn([1201,3])*.01;
% noise1 = randn([1201,3]);
% noise2 = randn([1201,3]);
% simulatedPosition = log.loggedData.posFlat(1:end,:) + (2*(noise1 - (min(noise1)/(max(noise1)-min(noise1)))) - 1)*.01;
% simulatedAngVelocity = log.loggedData.angVel(1:end,:) + (2*(noise2 - (min(noise2)/(max(noise2)-min(noise2)))) - 1)*.01;


hold on

data = struct("t",[],"px",[],"py",[],"pz",[],"vx",[],"vy",[],"vz",[],"wx",[],"wy",[],"wz",[],"q0",[],"q1",[],"q2",[],"q3",[]);

for i = 2:length(timeStamps) % Loop to step multiple times

    i
    time_elapsed = dt*i;
    data.t = [data.t,time_elapsed];
    z = [simulatedPosition(i,1);simulatedPosition(i,2);simulatedPosition(i,3);(simulatedPosition(i,1)-simulatedPosition(i-1,1))/dt;(simulatedPosition(i,2)-simulatedPosition(i-1,2))/dt;(simulatedPosition(i,3)-simulatedPosition(i-1,3))/dt;simulatedAngVelocity(i,1);simulatedAngVelocity(i,2);simulatedAngVelocity(i,3)];
    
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

figure(2);
clf; % Clear previous plots

% subplot(3,2,[1 3 5]) % Specify the position for the 3D plot
% 
% plot3(0,0,0,'o','MarkerSize',10)
% hold on
% plot3(data.py(2:end-1), data.pz(2:end-1), data.px(2:end-1), 'k-', 'LineWidth', 1.5);
% hold on
% plot3(data.py(end), data.pz(end), data.px(end), 'rx', 'MarkerSize',10);
% 
% grid on
% xlabel('py');
% ylabel('pz');
% zlabel('px');
% xlim([-1,1]);
% ylim([-1,1]);
% hold off


subplot(2,2,1)
plot(data.t, data.px, 'r-', data.t, data.py, 'g-', data.t, data.pz, 'b-');
title('Body Position');
legend('px', 'py', 'pz', 'Location', 'bestoutside');


subplot(2,2,2);
plot(data.t, data.vx, 'r-', data.t, data.vy, 'g-', data.t, data.vz, 'b-');
title('Body Velocity');
legend('u', 'v', 'w', 'Location', 'bestoutside');

subplot(2,2,3);
plot(data.t, data.wx, 'r-', data.t, data.wy, 'g-', data.t, data.wz, 'b-');
hold on
plot(log.loggedData.time, log.loggedData.angVel(:,1:3))
title('Angular Velocity');
legend('p_f', 'q_f', 'r_f','p_t','q_t','r_t', 'Location', 'bestoutside');

% plot(data.t,data.wz);
% hold on
% plot(log.loggedData.time,log.loggedData.angVel(:,3));
% legend("yaw-filter","yaw-sim")
%ylim([-1, 1]); % Set vertical axis limits


subplot(2,2,4);
plot(data.t, data.q0, 'r-', data.t, data.q1, 'g-', data.t, data.q2, 'b-', data.t, data.q3, 'k-');
title('Quaternions');
legend('q0', 'q1', 'q2', 'q3', 'Location', 'bestoutside');


real(P)
real(x)




