%% %%%%%%%%%%%%%%%% Plotting %%%%%%%%%%%%%%%

figure(1)
plot3(0,0,0,'o','MarkerSize',10)
hold on
plot3(log.loggedData.posFlat(end,2),log.loggedData.posFlat(end,3),log.loggedData.posFlat(end,1),'x','MarkerSize',10)
hold on
plot3(log.loggedData.posFlat(:,2),log.loggedData.posFlat(:,3),log.loggedData.posFlat(:,1))
grid on
xlabel('x')
ylabel('y')
zlabel('z')
title('Open Loop Trajectory')

%%
figure(2)
plot(log.loggedData.config.tSpan,log.loggedData.config.uSpan)
legend('u1','u2','u3','u4')

%%
figure(3)
plot(log.loggedData.time,log.loggedData.angleOfAttack)

%%
figure(4)
plot(log.loggedData.time,log.loggedData.velBody)
legend('x','y','z')

%%
figure(5)
plot(log.loggedData.time,log.loggedData.angVel)
legend('x','y','z')

%%
figure(6)
plot(log.loggedData.time,log.loggedData.q_bf)
legend('q0','q1','q2','q3')

%%
figure(7)
plot(log.loggedData.time,log.loggedData.angAccel)
legend('x','y','z')
%%
figure(8)
eul = quat2eul(log.loggedData.q_bf);
plot(log.loggedData.time,eul(3:-1:1))
legend('x','y','z')

%%
figure(9)
plot(log.loggedData.time,log.loggedData.MA_b);
legend('x','y','z')