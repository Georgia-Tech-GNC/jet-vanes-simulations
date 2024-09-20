function [del_xDot, log] = linearRocketModel(t,x,config)
% linearRocketModel Propagates linearized state space model about a
% reference trim point x0. Can perform open loop or closed loop using a
% flag. 
%
% INPUTS FROM CONFIG
% A - open loop dynamics (9x9)
% B - controls dynamics (9x4)
% x0 - trim point (reference state) (9x1)
% u0 - reference control to maintain the trim point (4x1)
%
% REMARKS
% ODE45 is solving for del_x, where del_x = x - x0 and del_u = u - u0
% Thrust is treated as a constant and reflected in u0, so if the change in
% thrust del_u(4) is zero, the system will not propagate


%% Print time to 2ndary terminal
persistent terminalCounter resetTerminalCounter;

if isempty(terminalCounter)
    terminalCounter = 0;
end

if isempty(resetTerminalCounter)
    resetTerminalCounter = 0;
end

terminalCounter = terminalCounter + 1;
resetTerminalCounter = resetTerminalCounter + 1;

if resetTerminalCounter >= 3000
     tprintf('linearRocketModel');
     resetTerminalCounter = 0;
end

if terminalCounter >= 100
    tprintf('linearRocketModel',num2str(t));
    terminalCounter = 0;
end


%% Extract config variables
A = config.A;
B = config.B;
x0 = config.x0;
u0 = config.u0;

%% Define stuff
del_x = x; % specify ode state as delta x

v_b_0 = x0(1:3);
q_bf_0 = [1;x0(7:9)];
v_f_0 = quat_rotate(quatconj(q_bf_0'),v_b_0');

u1_0 = u0(1);
u2_0 = u0(2);
u3_0 = u0(3);
u4_0 = u0(4);

% thrustCurve = config.nonlinConfig.thrustCurve;
% burnTime = config.nonlinConfig.burnTime;

% if runClosedLoop
%     r = interp1(tSpan,refAtd,t);
%     uExt = interp1(tSpan,uSpan,t);
%     u = r' - K*x + uExt';
% else
%     Mx = interp1(tSpan,uSpan(:,1),t);
%     My = interp1(tSpan,uSpan(:,2),t);
%     Mz = interp1(tSpan,uSpan(:,3),t);
%     u = [Mx;My;Mz];


% Get control inputs (TODO replace with runClosedLoop)
del_u1 = 0;
del_u2 = 0;
del_u3 = 0;
del_u4 = 0; %get_thrust(thrustCurve, t,burnTime);
del_u = [del_u1;del_u2;del_u3;del_u4]; % [Mroll Mpitch Myaw T]

del_vx = x(1);
del_vy = x(2);
del_vz = x(3);
del_wx = x(4);
del_wy = x(5);
del_wz = x(6);
del_q1 = x(7);
del_q2 = x(8);
del_q3 = x(9);

del_v_b = [del_vx;del_vy;del_vz];
del_q_bf = quatnormalize([1 del_q1 del_q2 del_q3]); % assume q0=1
del_v_f = quat_rotate(quatconj(del_q_bf),del_v_b'); % outputs 1x3

%% Calc XDOT
del_xDot = config.A*del_x + config.B*del_u;

%% LOG DATA
log.v_f = del_v_f + v_f_0; % 1x3
log.rollMoment = del_u1 + u1_0;
log.pitchMoment = del_u2 + u2_0;
log.yawMoment = del_u3 + u3_0;
log.thrust = del_u4 + u4_0;

% toc

end