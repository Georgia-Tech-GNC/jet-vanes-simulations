%% %%%%%%%%%%%%%%%% Plotting %%%%%%%%%%%%%%%

%% Estimated position
fig = figure(1)

subplot(3,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,1));
    hold on
end
grid on
hold off
ylabel('posFlat_x (m)')

subplot(3,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,2));
    hold on
end
grid on
hold off
ylabel('posFlat_y (m)')

subplot(3,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,3));
    hold on
end
grid on
hold off
ylabel('posFlat_z (m)')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Estimated Position');

%% Reference position
fig = figure(2)

subplot(3,1,1)
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,1));
grid on
ylabel('posFlat_x (m)')

subplot(3,1,2)
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,2));
grid on
ylabel('posFlat_y (m)')

subplot(3,1,3)
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,3));
grid on
ylabel('posFlat_z (m)')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Reference Position');

%% Sensed position
fig = figure(3)

subplot(3,1,1)
plot(log.loggedData.time,sensedData.posFlat(:,1));
grid on
ylabel('posFlat_x (m)')

subplot(3,1,2)
plot(log.loggedData.time,sensedData.posFlat(:,2));
grid on
ylabel('posFlat_y (m)')

subplot(3,1,3)
plot(log.loggedData.time,sensedData.posFlat(:,3));
grid on
ylabel('posFlat_z (m)')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Sensed Position');

%% Accelerometer measurements
fig = figure(3)

subplot(3,1,1)
plot(log.loggedData.time,sensedData.accelerometer(:,1));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.accelFlat(:,1));
grid on
ylabel('sf_x (m/s^2)')
legend('Accelerometer','AccelFlat')

subplot(3,1,2)
plot(log.loggedData.time,sensedData.accelerometer(:,2));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.accelFlat(:,2));
grid on
ylabel('sf_y (m/s^2)')

subplot(3,1,3)
plot(log.loggedData.time,sensedData.accelerometer(:,3));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.accelFlat(:,3));
grid on
ylabel('sf_z (m/s^2)')

% han=axes(fig,'visible','off'); 
% han.Title.Visible='on';
% han.XLabel.Visible='on';
% han.YLabel.Visible='on';
xlabel('time (s)');
title('Accelerometer Readings');

%% Estimated and referenced position
fig = figure(4)

subplot(3,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,1));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,1));
hold off
ylabel('posFlat_x (m)')
legend('Estimate','Reference')

subplot(3,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,2));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,2));
hold off
ylabel('posFlat_y (m)')
legend('Estimate','Reference')

subplot(3,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.posFlat(:,3));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.posFlat(:,3));
hold off
ylabel('posFlat_z (m)')
legend('Estimate','Reference')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Position');

%% Error position
fig = figure(5)

subplot(3,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.posFlat(:,1) - log(runIndex).loggedData.posFlat(:,1));
    hold on
end
grid on
hold off
ylabel('posFlat_x (m)')

subplot(3,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.posFlat(:,2) - log(runIndex).loggedData.posFlat(:,2));
    hold on
end
grid on
hold off
ylabel('posFlat_y (m)')

subplot(3,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.posFlat(:,3) - log(runIndex).loggedData.posFlat(:,3));
    hold on
end
grid on
hold off
ylabel('posFlat_z (m)')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Error Position');

%% Estimated and referenced velocity
fig = figure(6)

subplot(3,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.velFlat(:,1));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.velFlat(:,1));
hold off
ylabel('velFlat_x (m)')
legend('Estimate','Reference')

subplot(3,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.velFlat(:,2));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.velFlat(:,2));
hold off
ylabel('velFlat_y (m)')
legend('Estimate','Reference')

subplot(3,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.velFlat(:,3));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.velFlat(:,3));
hold off
ylabel('velFlat_z (m)')
legend('Estimate','Reference')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Velocity');

%% Velocity error

fig = figure(7)

subplot(3,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.velFlat(:,1) - log(runIndex).loggedData.velFlat(:,1));
    hold on
end
grid on
hold off
ylabel('velFlat_x (m)')

subplot(3,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.velFlat(:,2) - log(runIndex).loggedData.velFlat(:,2));
    hold on
end
grid on
hold off
ylabel('velFlat_y (m)')

subplot(3,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,refTraj.log.loggedData.velFlat(:,3) - log(runIndex).loggedData.velFlat(:,3));
    hold on
end
grid on
hold off
ylabel('velFlat_z (m)')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Error Velocity');

%% Estimated and referenced quaternion
fig = figure(8)

subplot(4,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.q_bf(:,1));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.q_bf(:,1));
hold off
ylabel('q_bf0')
legend('Estimate','Reference')

subplot(4,1,2)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.q_bf(:,2));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.q_bf(:,2));
hold off
ylabel('q_bf1')
legend('Estimate','Reference')

subplot(4,1,3)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.q_bf(:,3));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.q_bf(:,3));
hold off
ylabel('q_bf2')
legend('Estimate','Reference')

subplot(4,1,4)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.q_bf(:,4));
    hold on
end
grid on
plot(log.loggedData.time,refTraj.log.loggedData.q_bf(:,4));
hold off
ylabel('q_bf4')
legend('Estimate','Reference')

han=axes(fig,'visible','off'); 
han.Title.Visible='on';
han.XLabel.Visible='on';
han.YLabel.Visible='on';
xlabel(han,'time (s)');
title(han,'Quaternion');

%% GPS measurements
fig = figure(8)

subplot(3,1,1)
plot(log.loggedData.time,sensedData.posFlat(:,1));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.posFlat(:,1));
grid on
ylabel('p_x (m)')
legend('GPS','PosFlat')

subplot(3,1,2)
plot(log.loggedData.time,sensedData.posFlat(:,2));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.posFlat(:,2));
grid on
ylabel('p_y (m)')

subplot(3,1,3)
plot(log.loggedData.time,sensedData.posFlat(:,3));
hold on
plot(log.loggedData.time, refTraj.log.loggedData.posFlat(:,3));
grid on
ylabel('p_z (m)')

% han=axes(fig,'visible','off'); 
% han.Title.Visible='on';
% han.XLabel.Visible='on';
% han.YLabel.Visible='on';
xlabel('time (s)');
title('GPS Readings');