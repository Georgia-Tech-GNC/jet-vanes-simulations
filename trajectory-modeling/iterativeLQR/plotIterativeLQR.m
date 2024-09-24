fig = figure(1)

subplot(2,1,1)
for runIndex = 1:numRuns
    plot(log(runIndex).loggedData.time,log(runIndex).loggedData.q_bf);
    hold on
end
grid on
hold off
ylabel('True q_bf')

subplot(2,1,2)
for runIndex = 1:numRuns
    plot(log(runIndex).linLoggedData.time,log(runIndex).linLoggedData.q_bf);
    hold on
end
grid on
hold off
ylabel('Linearized q_bf')

% han=axes(fig,'visible','off'); 
% han.Title.Visible='on';
% han.XLabel.Visible='on';
% han.YLabel.Visible='on';
% xlabel(han,'time (s)');
% title(han,'Quaternion Trajectory')
xlabel('time (s)');
title('Quaternion Trajectory')

%%

figure(2)

for runIndex = 1:numRuns
    plot(log(runIndex).loggedData.time,log(runIndex).loggedData.q_bf - log(runIndex).linLoggedData.q_bf);
end
grid on
hold off
ylabel('q_bf')
xlabel('time (s)')
title('Quaternion Error')
legend('q0','q1','q2','q3')

%%

fig = figure(3)

subplot(2,1,1)
for runIndex = 1:numRuns
    plot(log(1).loggedData.time,log(runIndex).loggedData.velBody);
    hold on
end
grid on
hold off
ylabel('True v_b (m/s)')

subplot(2,1,2)
for runIndex = 1:numRuns
    plot(log(1).linLoggedData.time,log(runIndex).linLoggedData.velBody);
    hold on
end
grid on
hold off
ylabel('Linearized v_b (m/s')

% han=axes(fig,'visible','off'); 
% han.Title.Visible='on';
% han.XLabel.Visible='on';
% han.YLabel.Visible='on';
% xlabel(han,'time (s)');
% title(han,'Quaternion Trajectory')
xlabel('time (s)');
title('Velocity Trajectory')

%%

figure(4)

for runIndex = 1:1
    plot(log(1).loggedData.time,log(1).loggedData.v_f - log(1).linLoggedData.v_f);
end
grid on
hold off
ylabel('v_f (m/s)')
xlabel('time (s)')
title('Velocity Error')


%%

figure(6)

for runIndex = 1:1
    plot(log(1).loggedData.time,log(1).linLoggedData.thrust);
end
grid on
hold off
ylabel('Thrust (N)')
xlabel('time (s)')
title('Linearized Thrust')


%%
figure(7)

for runIndex = 1:1
    plot(log(1).loggedData.time,log(1).linLoggedData.velBody);
end
grid on
hold off
ylabel('v_b')
xlabel('time (s)')
title('Velocity Body')