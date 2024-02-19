clear
clc
close all

%%%%%%%%%% Define rocket struct (rkt) %%%%%%%%%
rkt.nx = 13; % number of states
rkt.nu = 4; % number of control inputs
rkt.time_step = 0.01;
rkt.time_span = [0:rkt.time_step:20]; % time span
<<<<<<< HEAD
rkt.thrust_curve = generate_thrust_curve(2000, 13); %2000 N T_max, 13 seconds burn time
% Initial state
=======

%% Physical rocket parameters
% rkt.T = 30; %thrust (N) % real thrust 30
% rkt.m = 1.201; % mass (kg)
% rkt.d = 0.0787; % diameter (m)
% rkt.R = d/2; % radius (m)
% rkt.h = 0.864; % length (m)
% rkt.r_CM = 0.36; % distance btw nozzle and CM (m)
% rkt.rho = 1.225; % air density (kg/m^3)
% rkt.g = 9.81; % gravity (m/s^2)

%% Initial state
>>>>>>> 090adcb8ae00274d5b35fae60a463949e16d32db
rkt.x0 = [0;        %u
          0;        %v
          0;        %w
          0;        %p
          0;        %q
          0;        %r
          0.7071;   %qw
          0;        %qx
          0.7071;   %qy
          0;        %qz
          0;        %PN
          0;        %PE
          0];       %PD

%%%%%%%% Generate trajectory %%%%%%%%

% Solve system with ode45
[rkt.t_hist, rkt.x_hist] = ode45(@(t,x) nonlinear_model(t,x),rkt.time_span,rkt.x0);

% Remove hell fall trajectory (TODO replace with ode45 options)
altitude = -1 .* rkt.x_hist(:,13);
alt_mask = altitude < 0;
true_end_time_index = find(alt_mask,1);
true_end_time = rkt.t_hist(true_end_time_index);
rkt.t_hist = rkt.t_hist(1:true_end_time_index);
rkt.x_hist = rkt.x_hist(1:true_end_time_index,:);
altitude = altitude(1:true_end_time_index);

% Generate xdot history
rkt.xdot_hist = zeros([true_end_time_index rkt.nx]);
for i = 1:true_end_time_index
    xdot = nonlinear_model(rkt.t_hist(i),rkt.x_hist(i,:));
    rkt.xdot_hist(i,:) = xdot';
end

% writematrix([rkt.t altitude rkt.x_hist(:,1) rkt.xdot_hist(:,1)])

%% %%%%%%%%%%%%%%%% Plotting %%%%%%%%%%%%%%%

figure

%plot3(rkt.x_hist(:,11),rkt.x_hist(:,12),altitude)


plot(rkt.t_hist,altitude,"LineWidth",2)
hold on
plot(rkt.t_hist,rkt.x_hist(:,1),"LineWidth",2)
hold on
%plot(rkt.t_hist,rkt.xdot_hist(:,1),"LineWidth",2) 
set(gca,'fontsize',14);
grid on
% title('altitude')
% xlabel('Time (seconds)')
% ylabel('State')
% xlim([0,60])