clear
clc
close all

%%%%%%%%%% Define rocket struct (rkt) %%%%%%%%%
rkt.nx = 13; % number of states
rkt.nu = 4; % number of control inputs
rkt.start_time = 0; % start time
rkt.end_time = 15; % end time

% Initial state
rkt.x0 = [0;        %u
          0;        %v
          0;        %w
          0;        %p
          0;        %q
          0;        %r
          0.707;    %qw
          0;        %qx
          0.707;    %qy
          0;        %qz
          0;        %PN
          0;        %PE
          0];       %PD

%%%%%%%% Generate trajectory %%%%%%%%
[rkt.t, rkt.x] = ode45(@(t,x) nonlinear_model(t,x,rkt),[rkt.start_time,rkt.end_time],rkt.x0);

figure

altitude = -1 .* rkt.x(:,13);
plot(rkt.t,altitude,"LineWidth",2)
set(gca,'fontsize',14);
grid on
title('altitude')
xlabel('Time (seconds)')
ylabel('State')
% xlim([0,60])