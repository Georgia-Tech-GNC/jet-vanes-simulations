clear;clc;close all

fprintf('Running initial attitude estimation algorithm...\n')

%% Reference states
N = 1000; % number of iterations
dt = 0.01;
time = [0:dt:N*dt]';
ref.pos_LLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
ref.p_ecef = repmat(lla2ecef(ref.pos_LLA),[N+1,1]);
ref.mag_dip = atan2d(2*tand(ref.pos_LLA(1)), 1);
ref.w_bf = zeros(N+1,3);
ref.a_f = repmat([0 0 0],[N+1,1]);
% ref.m_v = [27.5550 -2.4169 -16.0849]; % mag field in true NED
ref.yaw = 0; % deg, note accelerometer itself cannot detect changes in yaw
ref.pitch = 0; %5
ref.roll = 0;
ref.q_bf = repmat(eul2quat(deg2rad([ref.yaw ref.pitch ref.roll])),[N+1,1]); % quaternion from flat to body
ref.q_fv = eul2quat([0, deg2rad(90),0]); % quaternion from NED (n) to flat earth (f) % assume flat earth aligned with NED for now...
ref.q_vf = quatconj(ref.q_fv);

ref.q_bv = quatmultiply(ref.q_bf,ref.q_fv);
ref.q_vb = quatconj(ref.q_bv);

%% Generate sensor data
[IMU,GPS] = getSensorModel(ref.pos_LLA);
[sensed.a_b, sensed.w_bf sensed.m_b] = IMU(ref.a_f,ref.w_bf, quaternion(ref.q_bv));
mag = Magnetometer([0 0 0],[Inf Inf Inf],[1e-6 1e-6 1e-6],100);
sensed.m_b = mag.mag_reading(ref.p_ecef, ref.q_bv, time);
% Sensed mag field is just mag field in NED frame rotated to body frame

% There is a discrepancy in MATLAB's imuSensor, it is not reading the
% actual emulated acceleration reading. Might be a bug or intentional for
% some cursed reason. Here's a temporary fix to it
sensed.a_b = -sensed.a_b;

%% Initial attitude guess

q_bv = zeros(N+1,4);
q_bf = zeros(N+1,4);
% for i = 1:length(time)

% Read sensors
a_b = sensed.a_b(1,:)';
m_b = sensed.m_b(1,:)';

% Construct rotation matrix
eB_z = - a_b ./ norm(-a_b);
eB_y = cross(eB_z,m_b) ./ norm(cross(eB_z,m_b));
eB_x = cross(eB_y,eB_z) ./ norm(cross(eB_y,eB_z));

R_bv = [eB_x eB_y eB_z]'; % idk why the transpoe here but it works

q_bv0 = rotm2quat(R_bv); % initial estimate of quaternion from flat earth to body frame
%     q_bf(i,:) = quatmultiply(q_bv(i,:),ref.q_vf);

% end
%%
x_n0 = q_bv0';
p = 1;
P_n0 = [p 0 0 0;
        0 p 0 0;
        0 0 p 0;
        0 0 0 p];
Q = 0*eye(4);
% R(1:3,1:3) = 0.01*ones(3);
% R(4:6,4:6) = 0.01*ones(3);
% R(4:6,1:3) = 0*ones(3);
% R(1:3,4:6) = 0*ones(3);
r = 0.01;
R = [r 0 0 0 0 0;
     0 r 0 0 0 0;
     0 0 r 0 0 0;
     0 0 0 r 0 0;
     0 0 0 0 r 0;
     0 0 0 0 0 4];
[ekf, ekf_log] = make_ekf_struct(4,6,x_n0,P_n0,Q,R,N);

%% Main loop

for i = 1:ekf.loop_size

    ekf.t = time(i);
    ekf.dt = dt;

    a_b = sensed.a_b(i,:)' ./ norm(sensed.a_b(i,:));
    m_b = sensed.m_b(i,:)' ./ norm(sensed.m_b(i,:));

    % Measurement
    ekf.z = [a_b(1); a_b(2); a_b(3); m_b(1); m_b(2); m_b(3)];

    % Update
    ekf.h = observation_fn(ekf);
    ekf.dhdx = observation_jacob(ekf);
    ekf.K_n = kalman_gain(ekf);
    ekf.x_n = update_state(ekf);
    ekf.x_n = ekf.x_n ./ norm(ekf.x_n);
    ekf.P_n = update_covariance(ekf);

    % Predict
    ekf.f = state_transition_fn(ekf);
    ekf.dfdx = state_transition_jacob(ekf);
    ekf.x_next = predict_state(ekf);
    ekf.x_next = ekf.x_next ./ norm(ekf.x_next);
    ekf.P_next = predict_covariance(ekf);
%     ekf.P_next = ekf.P_n;
    
    ekf.x_prev = ekf.x_next;
    ekf.P_prev = ekf.P_next;


    %% Data logging
    ekf_log.t(i) = ekf.t;
%     ekf_log.P_n(i,1:ekf.nx,1:ekf.nx) = ekf.P_n;
    ekf_log.x_n(i,:) = ekf.x_n';
    ekf_log.z(i,:) = ekf.z';

end

ref.q_bv(1,:)
q_bv0
ekf_log.x_n(end,:)

%% Plot

figure(1)
subplot(4,1,1)
plot(time(1:end-1),ekf_log.x_n(:,1))
hold on
plot(time, ref.q_bv(:,1))
ylabel('$\mathbf{q}_0$','interpreter','latex','fontsize',22)
grid on
title('\textbf{Initial Quaternion Estimate}','interpreter','latex','fontsize',18)
legend('\textbf{Estimated}','\textbf{Reference}','Location', 'east','interpreter','latex','fontsize',11)

colororder(["#003057";"#957d18"])
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';

subplot(4,1,2)
plot(time(1:end-1),ekf_log.x_n(:,2))
hold on
plot(time, ref.q_bv(:,2))
ylabel('$\mathbf{q}_1$','interpreter','latex','fontsize',22)
grid on

colororder(["#003057";"#957d18"])
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';

subplot(4,1,3)
plot(time(1:end-1),ekf_log.x_n(:,3))
hold on
plot(time, ref.q_bv(:,3))
ylabel('$\mathbf{q}_2$','interpreter','latex','fontsize',22)
grid on

colororder(["#003057";"#957d18"])
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';

subplot(4,1,4)
plot(time(1:end-1),ekf_log.x_n(:,4))
hold on
plot(time, ref.q_bv(:,4))
ylabel('$\mathbf{q}_3$','interpreter','latex','fontsize',22)
grid on

colororder(["#003057";"#957d18"])
ax = gca;
ax.XMinorTick = 'on';
ax.YMinorTick = 'on';
ax.MinorGridLineStyle = ':';
ax.XMinorGrid = 'on';
ax.YMinorGrid = 'on';



% %% Plot
% figure(1)
% subplot(3,1,1)
% plot(time,sensed.a_b(:,1))
% ylabel('x','interpreter','latex','fontsize',18)
% grid on
% title('Accelerometer','interpreter','latex','fontsize',18)

% subplot(3,1,2)
% plot(time,sensed.a_b(:,2))
% ylabel('y','interpreter','latex','fontsize',18)
% grid on

% subplot(3,1,3)
% plot(time,sensed.a_b(:,3))
% xlabel('Time (sec)','interpreter','latex','fontsize',18)
% ylabel('z','interpreter','latex','fontsize',18)
% grid on

% %%
% figure(2)
% subplot(3,1,1)
% plot(time,sensed.m_b(:,1))
% ylabel('x','interpreter','latex','fontsize',18)
% grid on
% title('Magnetometer ($\mu T$)','interpreter','latex','fontsize',18)

% subplot(3,1,2)
% plot(time,sensed.m_b(:,2))
% ylabel('y','interpreter','latex','fontsize',18)
% grid on

% subplot(3,1,3)
% plot(time,sensed.m_b(:,3))
% xlabel('Time (sec)','interpreter','latex','fontsize',18)
% ylabel('z','interpreter','latex','fontsize',18)
% grid on

% %%
% figure(3)
% subplot(4,1,1)
% plot(time,q_bv(:,1))
% hold on
% plot(time, ref.q_bv(:,1))
% ylabel('q0','interpreter','latex','fontsize',18)
% grid on
% title('Quaternion','interpreter','latex','fontsize',18)
% legend('Estimated','Reference')

% subplot(4,1,2)
% plot(time,q_bv(:,2))
% hold on
% plot(time, ref.q_bv(:,2))
% ylabel('q1','interpreter','latex','fontsize',18)
% grid on

% subplot(4,1,3)
% plot(time,q_bv(:,3))
% hold on
% plot(time, ref.q_bv(:,3))
% ylabel('q2','interpreter','latex','fontsize',18)
% grid on

% subplot(4,1,4)
% plot(time,q_bv(:,4))
% hold on
% plot(time, ref.q_bv(:,4))
% ylabel('q3','interpreter','latex','fontsize',18)
% grid on
% %%
% observation_fn(tmp)
%% Local functions
function f = state_transition_fn(ekf)
    % Calculates next state for ground EKF

    f = [ekf.x_n(1);
         ekf.x_n(2);
         ekf.x_n(3);
         ekf.x_n(4)];
end

function dfdx = state_transition_jacob(ekf)
    % Calculates state transition jacobian for ground EKF

    dfdx = [1,0,0,0;
            0,1,0,0;
            0,0,1,0;
            0,0,0,1];

end
%%

function h = observation_fn(ekf)

    q0 = ekf.x_n(1);
    q1 = ekf.x_n(2);
    q2 = ekf.x_n(3);
    q3 = ekf.x_n(4);

    gx = 0;
    gy = 0;
    gz = -1;

%     mag_dip = 5.53*(pi/180);
%     mag_dip = 53.219376 * (pi/180);
%     r = (1/sqrt(cos(mag_dip)^2 + sin(mag_dip)^2)) * [cos(mag_dip); 0; sin(mag_dip)];
    r = [22.7729; -2.2175; 42.6042] ./ norm([22.7729; -2.2175; 42.6042]);
    rx = r(1);
    ry = r(2);
    rz = r(3);

    h = 2.*[gx*(0.5 - q2^2 - q3^2) + gy*(q0*q3 + q1*q2)     + gz*(q1*q3 - q0*q2);
            gx*(q1*q2 - q0*q3)     + gy*(0.5 - q1^2 - q3^2) + gz*(q0*q1 + q2*q3);
            gx*(q0*q2 + q1*q3)     + gy*(q2*q3 - q0*q1)     + gz*(0.5 - q1^2 - q2^2);
            rx*(0.5 - q2^2 - q3^3) + ry*(q0*q3 + q1*q2)     + rz*(q1*q3 - q0*q2);
            rx*(q1*q2 - q0*q3)     + ry*(0.5 - q1^2 - q3^3) + rz*(q0*q1 + q2*q3);
            rx*(q0*q2 + q1*q3)     + ry*(q2*q3 - q0*q1)     + rz*(0.5 - q1^2 - q2^2)];
    

end

function dhdx = observation_jacob(ekf)

    q0 = ekf.x_n(1);
    q1 = ekf.x_n(2);
    q2 = ekf.x_n(3);
    q3 = ekf.x_n(4);

    gx = 0;
    gy = 0;
    gz = -1;

%     mag_dip = 5.53*(pi/180);
%     mag_dip = 53.219376 * (pi/180);
%     r = (1/sqrt(cos(mag_dip)^2 + sin(mag_dip)^2)) * [cos(mag_dip); 0; sin(mag_dip)];
    r = [22.7729; -2.2175; 42.6042] ./ norm([22.7729; -2.2175; 42.6042]);
    rx = r(1);
    ry = r(2);
    rz = r(3);


    dhdx = 2 .* [ gx*q0 + gy*q3 - gz*q2,  gx*q1 + gy*q2 + gz*q3, -gx*q2 + gy*q1 - gz*q0, -gx*q3 + gy*q0 + gz*q1;
                 -gx*q3 + gy*q0 + gz*q1,  gx*q2 - gy*q1 + gz*q0,  gx*q1 + gy*q2 + gz*q3, -gx*q0 - gy*q3 + gz*q2;
                  gx*q2 - gy*q1 + gz*q0,  gx*q3 - gy*q0 - gz*q1,  gx*q0 + gy*q3 - gz*q2, gx*q1 + gy*q2 + gz*q3;
                  rx*q0 + ry*q3 - rz*q2,  rx*q1 + ry*q2 + rz*q3, -rx*q2 + ry*q1 - rz*q0, -rx*q3 + ry*q0 + rz*q1;
                 -rx*q3 + ry*q0 + rz*q1,  rx*q2 - ry*q1 + rz*q0,  rx*q1 + ry*q2 + rz*q3, -rx*q0 - ry*q3 + rz*q2;
                  rx*q2 - ry*q1 + rz*q0,  rx*q3 - ry*q0 - rz*q1,  rx*q0 + ry*q3 - rz*q2, rx*q1 + ry*q2 + rz*q3];


end