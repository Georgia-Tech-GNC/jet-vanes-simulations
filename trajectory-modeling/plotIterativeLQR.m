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
%axis equal

%%
figure(2)
plot(testConfig.tSpan,testConfig.uSpan)
legend('u1','u2','u3')

%%
figure(3)

for runIndex = 1:numRuns
    plot(log(1).loggedData.time,rad2deg(log(runIndex).loggedData.angleOfAttack), ...
        'LineWidth', 1.5);
    hold on
end
title('Angle of Attack Trajectory')
xlabel('Time (s)','FontSize', 12)
ylabel('Alpha (deg)','FontSize', 12)
% legend('1 deg','3 deg','6 deg', '9 deg')
grid on
hold off

% Enable minor tick marks
ax = gca; % Get current axis
ax.XMinorTick = 'on'; % Turn on minor ticks for x-axis
ax.YMinorTick = 'on'; % Turn on minor ticks for y-axis

% Customize the spacing of minor ticks
ax.MinorGridLineStyle = ':'; % Optional: dotted grid for minor ticks
ax.XMinorGrid = 'on'; % Turn on minor grid for x-axis
ax.YMinorGrid = 'on'; % Turn on minor grid for y-axis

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
    plot(log(1).loggedData.time,rad2deg(log(runIndex).loggedData.angVel), ...
        'LineWidth', 1.5);
    hold on
end
title('Body Angular Velocity')
ylabel('wbi_b (deg/s)','FontSize', 12)
xlabel('time (s)','FontSize', 12)
legend('Roll','Pitch','Yaw')
grid on
hold off

% Enable minor tick marks
ax = gca; % Get current axis
ax.XMinorTick = 'on'; % Turn on minor ticks for x-axis
ax.YMinorTick = 'on'; % Turn on minor ticks for y-axis

% Customize the spacing of minor ticks
ax.MinorGridLineStyle = ':'; % Optional: dotted grid for minor ticks
ax.XMinorGrid = 'on'; % Turn on minor grid for x-axis
ax.YMinorGrid = 'on'; % Turn on minor grid for y-axis

%%
figure(6)
plot(log.loggedData.time,log.loggedData.q_bf)
legend('q0','q1','q2','q3')

%%
figure(7)
plot(log.loggedData.time,rad2deg(log.loggedData.angAccel))
legend('x','y','z')
%%
figure(8)

subplot(3,1,1)
for runIndex = 1:numRuns
    eul = quat2eul(log(runIndex).loggedData.q_bf);
    plot(log(runIndex).loggedData.time,rad2deg(eul(:,3)), ...
         'LineWidth', 1.2)
    hold on
end
hold off
title('Euler Angles')
ylabel('Roll (x) (deg)','FontSize', 12)
grid on
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';


subplot(3,1,2)
for runIndex = 1:numRuns
    eul = quat2eul(log(runIndex).loggedData.q_bf);
    plot(log(runIndex).loggedData.time,rad2deg(eul(:,2)), ...
         'LineWidth', 1.5)
    hold on

end
hold off
ylabel('Pitch (y) (deg)','FontSize', 12)
grid on
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';

subplot(3,1,3)
for runIndex = 1:numRuns
    eul = quat2eul(log(runIndex).loggedData.q_bf);
    plot(log(runIndex).loggedData.time,rad2deg(eul(:,1)), ...
         'LineWidth', 1.5)
    hold on
end
hold off
xlabel('Time (s)','FontSize', 12)
ylabel('Yaw (z) (deg)','FontSize', 12)

grid on
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';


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

%%
figure(11)

for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.velBody(:,1), ...
        'LineWidth', 1.5);
    hold on
    plot(log(1).linLoggedData.time,log(runIndex).linLoggedData.velBody(:,1), ...
        'LineWidth', 1.5);
    hold on
end
title('Open Loop Velocity')
ylabel('velocity (m/s)','FontSize', 12)
xlabel('time (s)','FontSize', 12)
legend('Nonlinear','Linear Model')
grid on
hold off

% Enable minor tick marks
ax = gca; % Get current axis
ax.XMinorTick = 'on'; % Turn on minor ticks for x-axis
ax.YMinorTick = 'on'; % Turn on minor ticks for y-axis

% Customize the spacing of minor ticks
ax.MinorGridLineStyle = ':'; % Optional: dotted grid for minor ticks
ax.XMinorGrid = 'on'; % Turn on minor grid for x-axis
ax.YMinorGrid = 'on'; % Turn on minor grid for y-axis

%%
figure(12)

for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.ME_b, ...
        'LineWidth', 1.5);
    hold on
end
title('External Moment')
ylabel('ME_b (m/s)','FontSize', 12)
xlabel('time (s)','FontSize', 12)
grid on
hold off

%%
figure(12)

plot(log(1).loggedData.time,log(1).loggedData.l_p, ...
    'LineWidth', 1.5);
hold on
plot(log(1).loggedData.time,log(1).loggedData.n_a, ...
    'LineWidth', 1.5);
hold on
plot(log(1).loggedData.time,log(1).loggedData.n_r, ...
    'LineWidth', 1.5);
hold on
% plot(log(1).loggedData.time,log(1).loggedData.MA_b(:,3), ...
%     'LineWidth', 1.5);
% hold off


title('Aero Moments')
ylabel('moment (Nm)','FontSize', 12)
xlabel('time (s)','FontSize', 12)
grid on
legend('l_p','n_a','n_r','MA_b')

%%
figure(13)

% plot(log.loggedData.time,log.loggedData.posFlat(:,1))
% hold on
% plot(log.loggedData.time,log.loggedData.velFlat(:,1))
% hold on
% plot(log.loggedData.time,log.loggedData.accelFlat(:,1))
% hold on
plot(log.loggedData.time,log.loggedData.accelBody(:,1))

title('Data')
xlabel('time (s)','FontSize', 12)
grid on
legend('posFlat','velFlat','accelFlat','accelBody')