%%
figure(1)

subplot(4,1,1)
plot(log.time, log.q_bf(:,1))
hold on
plot(config.ref_traj.log.loggedData.time, config.ref_traj.log.loggedData.q_bf(:,1))
ylabel('q_bf_w')
grid on

subplot(4,1,2)
plot(log.time, log.q_bf(:,2))
hold on
plot(config.ref_traj.log.loggedData.time, config.ref_traj.log.loggedData.q_bf(:,2))
ylabel('q_bf_x')
grid on

subplot(4,1,3)
plot(log.time, log.q_bf(:,3))
hold on
plot(config.ref_traj.log.loggedData.time, config.ref_traj.log.loggedData.q_bf(:,3))
ylabel('q_bf_y')
grid on

subplot(4,1,4)
plot(log.time, log.q_bf(:,4))
hold on
plot(config.ref_traj.log.loggedData.time, config.ref_traj.log.loggedData.q_bf(:,4))
ylabel('q_bf_z')
grid on


xlabel('time (s)')
legend('Estimated', 'Reference')
