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

P = 50*eye(13,13); % Initial Covariance, change to be higher than all final covariances
P(10,10) = .1;
P(11,11) = .1;
P(12,12) = .1;
P(13,13) = .1;

% P(1,4) = 25;
% P(4,1) = 25;

% ^ this doesn't work, final covariance is the same and cross-cov disappears

Q = [25 0 0 0 0 0 0 0 0 0 0 0 0
     0 25 0 0 0 0 0 0 0 0 0 0 0
     0 0 25 0 0 0 0 0 0 0 0 0 0
     0 0 0 16 0 0 0 0 0 0 0 0 0
     0 0 0 0 16 0 0 0 0 0 0 0 0
     0 0 0 0 0 16 0 0 0 0 0 0 0
     0 0 0 0 0 0 1 0 0 0 0 0 0
     0 0 0 0 0 0 0 1 0 0 0 0 0
     0 0 0 0 0 0 0 0 1 0 0 0 0
     0 0 0 0 0 0 0 0 0 .0001 0 0 0
     0 0 0 0 0 0 0 0 0 0 .0001 0 0
     0 0 0 0 0 0 0 0 0 0 0 .0001 0
     0 0 0 0 0 0 0 0 0 0 0 0 .0001]; % Process Noise Covariance 



R = [25  0  0  0  0  0  0  0  0
      0 25  0  0  0  0  0  0  0
      0  0 25  0  0  0  0  0  0
      0  0  0 16  0  0  0  0  0  
      0  0  0  0 16  0  0  0  0
      0  0  0  0  0 16  0  0  0
      0  0  0  0  0  0  .09  0  0
      0  0  0  0  0  0  0  .09  0
      0  0  0  0  0  0  0  0  .09]; % Measurement Noise Covariance probably needs to change due to sensor fusion



dt = 0.01; % time of epoch


timeStamps = log.loggedData.time(1:end);

% add drift to GNCSIM log
copylog = struct(log);
% for i = 2:length(timeStamps)
%     copylog.loggedData.posFlat(i,1) = copylog.loggedData.posFlat(i,1) + (15 + .2*i);
%     copylog.loggedData.posFlat(i,2:3) = copylog.loggedData.posFlat(i,2:3) + (5 + .001*i);
%     copylog.loggedData.velBody(i,1) = copylog.loggedData.velBody(i,1) + (5 + .01*i);
%     copylog.loggedData.velBody(i,2:3) = copylog.loggedData.velBody(i,2:3) + (3 + .001*i);
% end
% undrifted
for i = 2:length(timeStamps)
    copylog.loggedData.posFlat(i,1) = copylog.loggedData.posFlat(i,1);
    copylog.loggedData.posFlat(i,2:3) = copylog.loggedData.posFlat(i,2:3);
    copylog.loggedData.velBody(i,1) = copylog.loggedData.velBody(i,1);
    copylog.loggedData.velBody(i,2:3) = copylog.loggedData.velBody(i,2:3);
end



%make sure to edit based on initial P
data = struct("t",[0],"px",[0],"py",[0],"pz",[0],"vx",[0],"vy",[0],"vz",[0],"wx",[0],"wy",[0],"wz",[0],"q0",[1],"q1",[0],"q2",[0],"q3",[0], ...
    "P_px",[50],"P_py",[50],"P_pz",[50],"P_vx",[50],"P_vy",[50],"P_vz",[50],"P_wx",[50],"P_wy",[50],"P_wz",[50],"P_q0",[.1],"P_q1",[.1],"P_q2",[.1],"P_q3",[.1], "y_mag",[0], ...
    "px_e",[0],"py_e",[0],"pz_e",[0],"vx_e",[0],"vy_e",[0],"vz_e",[0],"wx_e",[0],"wy_e",[0],"wz_e",[0],"q0_e",[0],"q1_e",[0],"q2_e",[0],"q3_e",[0],"y_px",[0],"y_vx",[0]);

for i = 2:length(timeStamps) % Loop to step multiple times

    % if i >= 452 && i < 1032
    %     R(4,4) = 4;
    %     R(5,5) = 4;
    %     R(6,6) = 4;
    %     %R(5,5) = 1;
    % end
   
  

    simulatedPosition = copylog.loggedData.posFlat(1:end,:) + randn([1201,3]) * 2.5;
    quat_rotate = [2*(x(10)^2+x(11)^2) - 1, 2*(x(11)*x(12)-x(10)*x(13)), 2*(x(11)*x(13)+x(10)*x(12));
    2*(x(11)*x(12)-x(10)*x(13)), 2*(x(10)^2+x(12)^2) - 1, 2*(x(12)*x(13)-x(10)*x(11));
    2*(x(11)*x(13)-x(10)*x(12)), 2*(x(12)*x(13)+x(10)*x(11)), 2*(x(10)^2+x(13)^2) - 1];
    simulatedVelocity = copylog.loggedData.velBody(1:end,:) + randn([1201,3]) * 2.5;
    simulatedAngVelocity = copylog.loggedData.angVel(1:end,:) + randn([1201,3]) * 0.025;

   

    

   


    time_elapsed = dt*i;
    data.t = [data.t,timeStamps(i)];
    z = [simulatedPosition(i,1);simulatedPosition(i,2);simulatedPosition(i,3);simulatedVelocity(i,1);simulatedVelocity(i,2);simulatedVelocity(i,3);simulatedAngVelocity(i,1);simulatedAngVelocity(i,2);simulatedAngVelocity(i,3)];
    


    [x,P,y_mag,y] = ukfStepDrift(x,P,Q,R,alpha,beta,kappa,num_states,dt,z,time_elapsed);
    x = real(x);
    P = real(P);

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

    data.P_px = [data.P_px,P(1,1)];
    data.P_py = [data.P_py,P(2,2)];
    data.P_pz = [data.P_pz,P(3,3)];
    data.P_vx = [data.P_vx,P(4,4)];
    data.P_vy = [data.P_vy,P(5,5)];
    data.P_vz = [data.P_vz,P(6,6)];
    data.P_wx = [data.P_wx,P(7,7)];
    data.P_wy = [data.P_wy,P(8,8)];
    data.P_wz = [data.P_wz,P(9,9)];
    data.P_q0 = [data.P_q0,P(10,10)];
    data.P_q1 = [data.P_q1,P(11,11)];
    data.P_q2 = [data.P_q2,P(12,12)];
    data.P_q3 = [data.P_q3,P(13,13)];
    
    data.y_mag = [data.y_mag,y_mag]; %max for no drift ~ 12
    data.y_px = [data.y_px,y(1)];
    data.y_vx = [data.y_vx,y(4)];

    data.px_e = [data.px_e, x(1) - copylog.loggedData.posFlat(i,1)];
    data.py_e = [data.py_e, x(2) - copylog.loggedData.posFlat(i,2)];
    data.pz_e = [data.pz_e, x(3) - copylog.loggedData.posFlat(i,3)];
    data.vx_e = [data.vx_e, x(4) - copylog.loggedData.velBody(i,1)];
    data.vy_e = [data.vy_e, x(5) - copylog.loggedData.velBody(i,2)];
    data.vz_e = [data.vz_e, x(6) - copylog.loggedData.velBody(i,3)];
    data.wx_e = [data.wx_e, x(7) - copylog.loggedData.angVel(i,1)];
    data.wy_e = [data.wy_e, x(8) - copylog.loggedData.angVel(i,2)];
    data.wz_e = [data.wz_e, x(9) - copylog.loggedData.angVel(i,3)];
    data.q0_e = [data.q0_e, x(10) - copylog.loggedData.q_bf(i,1)];
    data.q1_e = [data.q1_e, x(11) - copylog.loggedData.q_bf(i,2)];
    data.q2_e = [data.q2_e, x(12) - copylog.loggedData.q_bf(i,3)];
    data.q3_e = [data.q3_e, x(13) - copylog.loggedData.q_bf(i,4)];
   

end

P
x

%% px
figure(2)
subplot(1,2,1)
plot(data.t,real(data.px(1,:)),'r-',copylog.loggedData.time,copylog.loggedData.posFlat(:,1),'k-',timeStamps', simulatedPosition(:,1),'b-');
title('Body Position x')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_px(1,:)));
title('px Covariance')
axis square

%% py
figure(3)
subplot(1,2,1)
plot(data.t,data.py,'r-',copylog.loggedData.time,copylog.loggedData.posFlat(:,2),'k-',timeStamps', simulatedPosition(:,2),'b-');
title('Body Position y')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_py(1,:)));
title('py Covariance')
axis square

%% pz
figure(4)
subplot(1,2,1)
plot(data.t,data.pz,'r-',copylog.loggedData.time,copylog.loggedData.posFlat(:,3),'k-',timeStamps', simulatedPosition(:,3),'b-');
title('Body Position z')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_pz(1,:)));
title('pz Covariance')
axis square

%% u
figure(5)
subplot(1,2,1)
plot(data.t,data.vx,'r-',copylog.loggedData.time,log.copyloggedData.velBody(:,1),'k-',timeStamps', simulatedVelocity(:,1),'b-');
title('Body Velocity u')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_vx(1,:)));
title('u Covariance')
axis square

%% v
figure(6)
subplot(1,2,1)
plot(data.t,data.vy,'r-',copylog.loggedData.time,copylog.loggedData.velBody(:,2),'k-',timeStamps', simulatedVelocity(:,2),'b-');
title('Body Velocity v')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_vy(1,:)));
title('v Covariance')
axis square

%% w
figure(7)
subplot(1,2,1)
plot(data.t,data.vz,'r-',copylog.loggedData.time,copylog.loggedData.velBody(:,3),'k-',timeStamps', simulatedVelocity(:,3),'b-');
title('Body Velocity w')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_vz(1,:)));
title('w Covariance')
axis square

%% p
figure(8)
subplot(1,2,1)
plot(data.t,data.wx,'r-',copylog.loggedData.time,copylog.loggedData.angVel(:,1),'k-',timeStamps', simulatedAngVelocity(:,1),'b-');
title('Angular Velocity p')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_wx(1,:)));
title('p Covariance')
axis square

%% q
figure(9)
subplot(1,2,1)
plot(data.t,data.wy,'r-',copylog.loggedData.time,copylog.loggedData.angVel(:,2),'k-',timeStamps', simulatedAngVelocity(:,2),'b-');
title('Angular Velocity q')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_wy(1,:)));
title('q Covariance')
axis square

%% r
figure(10)
subplot(1,2,1)
plot(data.t,data.wz,'r-',copylog.loggedData.time,copylog.loggedData.angVel(:,3),'k-',timeStamps', simulatedAngVelocity(:,3),'b-');
title('Angular Velocity r')
legend('UKF','Expected','Sensor','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_wz(1,:)));
title('r Covariance')
axis square

%% q0
figure(11)
subplot(1,2,1)
plot(data.t,data.q0,'r-',copylog.loggedData.time,copylog.loggedData.q_bf(:,1));
title('q0')
legend('UKF','Expected','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_q0(1,:)));
title('q0 Covariance')
axis square

%% q1
figure(12)
subplot(1,2,1)
plot(data.t,data.q1,'r-',copylog.loggedData.time,copylog.loggedData.q_bf(:,2));
title('q1')
legend('UKF','Expected','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_q1(1,:)));
title('q1 Covariance')
axis square

%% q2
figure(13)
subplot(1,2,1)
plot(data.t,data.q2,'r-',copylog.loggedData.time,copylog.loggedData.q_bf(:,3));
title('q2')
legend('UKF','Expected','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_q2(1,:)));
title('q2 Covariance')
axis square

%% q3
figure(14)
subplot(1,2,1)
plot(data.t,data.q3,'r-',copylog.loggedData.time,copylog.loggedData.q_bf(:,4));
title('q3')
legend('UKF','Expected','Location','best')
axis square

subplot(1,2,2)
plot(data.t,real(data.P_q3(1,:)));
title('q3 Covariance')
axis square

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
title('Angular Velocities');
legend('p', 'q', 'r', 'Location', 'bestoutside');

subplot(3,2,6)
plot(data.t, data.q0, 'r-', data.t, data.q1, 'g-', data.t, data.q2, 'b-', data.t, data.q3, 'k-');
title('Quaternions');
legend('q0', 'q1', 'q2', 'q3', 'Location', 'bestoutside');






