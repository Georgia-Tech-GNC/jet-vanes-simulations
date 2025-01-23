clear;clc;close all

fprintf('Running initial attitude estimation algorithm...\n')

%% Reference states
N = 100; % number of iterations
dt = 0.01;
time = 0:dt:N*dt;
ref.pos_LLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
ref.yaw = 0; % deg
% NOTE: accelerometer itself cannot detect changes in yaw
ref.pitch = 45;
ref.roll = 0;
ref.q_bf = repmat( eul2quat(deg2rad([ref.yaw ref.pitch ref.roll])), [N+1,1] ); % specified in ZYX sequence
ref.w_bf = zeros(N+1,3);
ref.a_f = repmat([0 0 0],[N+1,1]);

%% Generate sensor data
q_fn = [0.707106781186548 0 0.707106781186547 0];
[IMU,GPS] = getSensorModel(ref.pos_LLA);
[sensed.a_b, sensed.w_bf, sensed.m_b] = IMU(ref.a_f,ref.w_bf,quaternion(ref.q_bf));


%% Estimate initial attitude

q_bf = zeros(N+1,4);
for i = 1:length(time)

    % Read sensors
    a_b = sensed.a_b(i,:)';
    m_b = sensed.m_b(i,:)';
    
    % Construct rotation matrix
    tmp0 = cross(a_b, m_b);
    tmp1 = cross(tmp0,a_b);
    tmp2 = a_b;

    % Normalize
    tmp0 = tmp0 ./ norm(tmp0);
    tmp1 = tmp1 ./ norm(tmp1);
    tmp2 = tmp2 ./ norm(tmp2);

    R_bf = [tmp1 tmp0 tmp2];

    q_bf(i,:) = rotm2quat(R_bf);

end

%% Plot
figure(1)
subplot(3,1,1)
plot(time,sensed.a_b(:,1))
ylabel('x','interpreter','latex','fontsize',18)
grid on
title('Accelerometer','interpreter','latex','fontsize',18)

subplot(3,1,2)
plot(time,sensed.a_b(:,2))
ylabel('y','interpreter','latex','fontsize',18)
grid on

subplot(3,1,3)
plot(time,sensed.a_b(:,3))
xlabel('Time (sec)','interpreter','latex','fontsize',18)
ylabel('z','interpreter','latex','fontsize',18)
grid on

%%
figure(2)
subplot(3,1,1)
plot(time,sensed.m_b(:,1))
ylabel('x','interpreter','latex','fontsize',18)
grid on
title('Magnetometer','interpreter','latex','fontsize',18)

subplot(3,1,2)
plot(time,sensed.m_b(:,2))
ylabel('y','interpreter','latex','fontsize',18)
grid on

subplot(3,1,3)
plot(time,sensed.m_b(:,3))
xlabel('Time (sec)','interpreter','latex','fontsize',18)
ylabel('z','interpreter','latex','fontsize',18)
grid on

%%
figure(3)
subplot(4,1,1)
plot(time,q_bf(:,1))
hold on
plot(time, ref.q_bf(:,1))
ylabel('q0','interpreter','latex','fontsize',18)
grid on
title('Quaternion','interpreter','latex','fontsize',18)
legend('Estimated','Reference')

subplot(4,1,2)
plot(time,q_bf(:,2))
hold on
plot(time, ref.q_bf(:,2))
ylabel('q1','interpreter','latex','fontsize',18)
grid on
title('Quaternion','interpreter','latex','fontsize',18)

subplot(4,1,3)
plot(time,q_bf(:,3))
hold on
plot(time, ref.q_bf(:,3))
ylabel('q2','interpreter','latex','fontsize',18)
grid on

subplot(4,1,4)
plot(time,q_bf(:,4))
hold on
plot(time, ref.q_bf(:,4))
ylabel('q3','interpreter','latex','fontsize',18)
grid on