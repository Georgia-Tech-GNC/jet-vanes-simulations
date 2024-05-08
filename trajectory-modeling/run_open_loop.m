if ~exist('GLOBAL_FLAG_SETUP','var')
    fprintf('ERROR: Jet vanes sims not setup correctly, run setup.m first!\n');
    return;
end

fprintf('Runnning open loop trajectory generator...\n');

%%%%%%%%%% Define rocket struct (rkt) %%%%%%%%%
fprintf('Defining rocket parameters...\n');
rkt.nx = 13; % number of states
rkt.nu = 4; % number of control inputs
rkt.time_step = 0.01;
rkt.time_span = 120;
rkt.thrust_curve = generate_thrust_curve(2000, 13); %2000 N T_max, 13 seconds burn time

%% Physical rocket parameters
rkt.motor_burn_time = 13; % motor burn time (s)
rkt.m = 30; % mass (kg)
rkt.d = 0.0787; % diameter (m)
rkt.R = rkt.d/2; % radius (m)
rkt.h = 0.864; % length (m)
rkt.r_CM = 0.36; % distance btw nozzle and CM (m)
rkt.rho = 1.225; % air density (kg/m^3)
rkt.g = 9.81; % gravity (m/s^2)

%% Rocket motor params TODO

%% Rocket aero params TODO
% rkt.aero. = 2*pi; % lift stability derivative

%% Rocket environment params TODO
% wind velocity

%% Initial state
rkt.x0 = [0;        %u
          0;        %v
          0;        %w
          0;        %p
          0;        %q
          0;        %r
          0.7071;   %q0
          0;        %q1
          0.7071;   %q2
          0;        %q3
          0;        %PN
          0;        %PE
          0];       %PD

%%%%%%%%%%%%%% Open loop control %%%%%%%%%%%%%%%%%
rkt.control_input.u1 = @(t) 0.01*sin(0.1*t);
rkt.control_input.u2 = @(t) 0;
rkt.control_input.u3 = @(t) 0.01*sin(0.1*t);
rkt.control_input.u4 = @(t) 0;


%%%%%%%% Generate trajectory %%%%%%%%

% define event function
rkt.options = odeset('Events',@rocket_events);

% Generate trajectory with ode45
% t (time history)
% x (state history)
% te (times at which events occurred),
% ye (state at times of events)
% ie (indices into the vector returned by the event fn)
fprintf('Solving rocket ode...\n')
[traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocket_ode(t,x,rkt,rkt.control_input), ...
                                                           [0:rkt.time_step:rkt.time_span], ...
                                                           rkt.x0, ...
                                                           rkt.options);
traj.altitude = -1 .* traj.x(:,13);
% ... TODO add more stuff

% Log xdot history
[traj.length ~] = size(traj.t); % length of trajectory time array
traj.xdot = zeros([traj.length, rkt.nx]);
for i = 1:traj.length
    xdot = rocket_ode(traj.t(i),traj.x(i,:),rkt,rkt.control_input);
    traj.xdot(i,:) = xdot';
end

fprintf('Done!\n');

% writematrix([traj.t, traj.altitude, traj.x(:,1), traj.xdot(:,1)]) %TODO make it write to data directory

%% %%%%%%%%%%%%%%%% Plotting %%%%%%%%%%%%%%%

% figure

plot3(traj.x(:,11),traj.x(:,12),traj.altitude)
grid on
xlabel('x')
ylabel('y')
zlabel('z')
title('Open Loop Trajectory')


% plot(traj.t,traj.altitude,"LineWidth",2)
%hold on
%plot(traj.t,traj.x(:,1),"LineWidth",2)
%hold on
%plot(traj.t,traj.xdot(:,1),"LineWidth",2) 
% set(gca,'fontsize',14);
% grid on
%title('altitude')
%xlabel('Time (seconds)')
%ylabel('State')
% xlim([0,60])
%legend('altitude','velocity')