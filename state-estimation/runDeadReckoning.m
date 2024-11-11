refTraj = open('data/correct_1d_flight.mat');
[x, v, q] = deadReckoning(refTraj.log.loggedData.accelFlat, refTraj.log.loggedData.angVel, refTraj.log.loggedData.q_bf, 0.01);

% Compare the results from the dead reckoning estimate to the logged data.
figure;
subplot(3,1,1);
plot(refTraj.log.loggedData.posFlat(:,1));
hold on;
plot(x(:,1));
title('X Position');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(3,1,2);
plot(refTraj.log.loggedData.posFlat(:,2));
hold on;
plot(x(:,2));
title('Y Position');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(3,1,3);
plot(refTraj.log.loggedData.posFlat(:,3));
hold on;
plot(x(:,3));
title('Z Position');
legend('Logged Data','Dead Reckoning Estimate');
grid

figure;
subplot(3,1,1);
plot(refTraj.log.loggedData.velFlat(:,1));
hold on;
plot(v(:,1));
title('X Velocity');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(3,1,2);
plot(refTraj.log.loggedData.velFlat(:,2));
hold on;
plot(v(:,2));
title('Y Velocity');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(3,1,3);
plot(refTraj.log.loggedData.velFlat(:,3));
hold on;
plot(v(:,3));
title('Z Velocity');
legend('Logged Data','Dead Reckoning Estimate');
grid

figure;
subplot(4,1,1);
plot(refTraj.log.loggedData.q_bf(:,1));
hold on;
plot(q(:,1));
title('Quaternion 1');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(4,1,2);
plot(refTraj.log.loggedData.q_bf(:,2));
hold on;
plot(q(:,2));
title('Quaternion 2');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(4,1,3);
plot(refTraj.log.loggedData.q_bf(:,3));
hold on;
plot(q(:,3));
title('Quaternion 3');
legend('Logged Data','Dead Reckoning Estimate');
grid
subplot(4,1,4);
plot(refTraj.log.loggedData.q_bf(:,4));
hold on;
plot(q(:,4));
title('Quaternion 4');
legend('Logged Data','Dead Reckoning Estimate');
grid