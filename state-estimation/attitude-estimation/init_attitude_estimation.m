clear;clc;close all

fprintf('Running initial attitude estimation algorithm...\n')

%% Reference states
N = 100; % number of iterations
dt = 0.01;
time = 0:dt:N*dt;
ref.pos_LLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
ref.w_bf = zeros(N+1,3);
ref.a_f = repmat([0 0 0],[N+1,1]);
ref.m_n = [27.5550 -2.4169 -16.0849]; % mag field in true NED
ref.yaw = 0; % deg, note accelerometer itself cannot detect changes in yaw
ref.pitch = 5;
ref.roll = 0;
ref.q_bf = eul2quat(deg2rad([ref.yaw ref.pitch ref.roll])); % quaternion from flat to body
ref.q_fn = eul2quat([0, deg2rad(90),0]); % quaternion from NED (n) to flat earth (f) % assume flat earth aligned with NED for now...
ref.q_nf = quatconj(ref.q_fn);

ref.q_bn = repmat( quatmultiply(ref.q_bf,ref.q_fn), [N+1,1] );
ref.q_nb = quatconj(ref.q_bn);

%% Generate sensor data
[IMU,GPS] = getSensorModel(ref.pos_LLA);
[sensed.a_b, sensed.w_bf, sensed.m_b] = IMU(ref.a_f,ref.w_bf, quaternion(ref.q_bn));
% Sensed mag field is just mag field in NED frame rotated to body frame

% There is a discrepancy in MATLAB's imuSensor, it is not reading the
% actual emulated acceleration reading. Might be a bug or intentional for
% some cursed reason. Here's a temporary fix to it
sensed.a_b = -sensed.a_b;

%% Estimate initial attitude

q_bn = zeros(N+1,4);
q_bf = zeros(N+1,4);
for i = 1:length(time)

    % Read sensors
    a_b = sensed.a_b(i,:)';
    m_b = sensed.m_b(i,:)';
    
    % Construct rotation matrix
    eB_z = - a_b ./ norm(-a_b);
    eB_y = cross(eB_z,m_b) ./ norm(cross(eB_z,m_b));
    eB_x = cross(eB_y,eB_z) ./ norm(cross(eB_y,eB_z));

    R_bn = [eB_x eB_y eB_z]'; % idk why the transpoe here but it works

    q_bn(i,:) = rotm2quat(R_bn);
%     q_bf(i,:) = quatmultiply(q_bn(i,:),ref.q_nf);

end

%%
fprintf('q_bn check\n')
ref.q_bn(1,:)
q_bn(1,:)

% fprintf('q_bf check\n')
% ref.q_bf(1,:)
% ecomp_q_bf(1,:)
% q_bf(1,:)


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
plot(time,q_bn(:,1))
hold on
plot(time, ref.q_bn(:,1))
ylabel('q0','interpreter','latex','fontsize',18)
grid on
title('Quaternion','interpreter','latex','fontsize',18)
legend('Estimated','Reference')

subplot(4,1,2)
plot(time,q_bn(:,2))
hold on
plot(time, ref.q_bn(:,2))
ylabel('q1','interpreter','latex','fontsize',18)
grid on

subplot(4,1,3)
plot(time,q_bn(:,3))
hold on
plot(time, ref.q_bn(:,3))
ylabel('q2','interpreter','latex','fontsize',18)
grid on

subplot(4,1,4)
plot(time,q_bn(:,4))
hold on
plot(time, ref.q_bn(:,4))
ylabel('q3','interpreter','latex','fontsize',18)
grid on