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
% axis equal

%%

figure(2)
plot(log(1).loggedData.time,log.loggedData.posFlat);
title('Position Trajectory')
xlabel('Time (s)')
ylabel('Position (m)')
legend('x','y','z')
grid on
hold off


%%
figure(2)
plot(testConfig.tSpan,testConfig.uSpan)
legend('u1','u2','u3')

%%
figure(3)

for runIndex = 1:numRuns
    plot(log(1).loggedData.time,rad2deg(log(runIndex).loggedData.angleOfAttack));
    hold on
end
title('Angle of Attack Trajectory')
xlabel('Time (s)')
ylabel('Alpha (deg)')
% legend('1 deg','3 deg','6 deg', '9 deg')
grid on
hold off

%%
figure(4)
plot(log.loggedData.time,log.loggedData.velBody)
legend('x','y','z')
title('Body Velocity')
ylabel('v_b (m/s)')
xlabel('Time (s)')
grid on

%%
figure(5)

for runIndex = 1:numRuns
    plot(log(1).loggedData.time,rad2deg(log(runIndex).loggedData.angVel(:,3)));
    hold on
end
title('Body Angular Velocity')
ylabel('wbi_b (deg/s)')
xlabel('time (s)')
% legend('1 deg','3 deg','6 deg', '9 deg')
grid on
hold off

%%
figure(6)
plot(log.loggedData.time,log.loggedData.q_bf)
legend('q0','q1','q2','q3')

title('Quaternion Trajectory')
ylabel('q')
xlabel('time (s)')
grid on
hold off

%%
figure(7)
plot(log.loggedData.time,log.rad2deg(loggedData.angAccel))
legend('x','y','z')
%%
figure(8)
eul = quat2eul(log.loggedData.q_bf);
plot(log.loggedData.time,rad2deg(eul(:,3:-1:1)))
legend('x','y','z')
title('Euler Angles')
ylabel('Angle (deg)')
xlabel('Time (s)')
grid on

%%
figure(9)
plot(log.loggedData.time, log.loggedData.MT_b)
legend('Roll', 'Pitch', 'Yaw')
title('Thrust Moment')
ylabel('Thrust Moment (Nm)')
xlabel('Time (s)')
grid on

%%
figure(10)
plot(log.loggedData.time, log.loggedData.MA_b)
legend('x','y','z')
title('Aero Moment')
ylabel('Aero Moment (Nm)')
xlabel('Time (s)')
grid on
