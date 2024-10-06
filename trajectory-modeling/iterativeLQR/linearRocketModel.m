function [xDot, log] = linearRocketModel(t,x,config)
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
% x and xDot are total states - NOT delta states because the ode requires knowledge
% of the total state in order to choose the correct LQR gain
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

% delete soon..
% A = config.A;
% B = config.B;
% K = config.K;
% x0 = config.x0;
% u0 = config.u0;

% xRefSpan = config.xRefSpan;
tSpan = config.tSpan;
uSpan = config.uSpan; % total u, not delta u
runClosedLoop = config.runClosedLoop;
trimpoint_struct_arr = config.trimpoint_struct_arr;


%% Extract states

% Total states
vx = x(1);
vy = x(2);
vz = x(3);
wx = x(4);
wy = x(5);
wz = x(6);
q1 = x(7);
q2 = x(8);
q3 = x(9);

v_b = [vx;vy;vz];
angVel = [wx;wy;wz];
q_bf = [1;q1;q2;q3];
v_f = quat_rotate(quatconj(q_bf'),v_b'); % outputs 1x3


%% EXTERNAL MOMENTS
% Note: similar performance issues as controls
if uSpan == 0 % interp1 strong effect on sim perf
    uExt_x = 0;
    uExt_y = 0;
    uExt_z = 0;
else
    uExt_x = interp1(tSpan,uSpan(:,1),t);
    uExt_y = interp1(tSpan,uSpan(:,2),t);
    uExt_z = interp1(tSpan,uSpan(:,3),t);

    % NOTE: for f(x,u) do this instead
    % MT_bx = u(1);
    % MT_by = u(2);
    % MT_bz = u(3);
end
del_uExt = [uExt_x;uExt_y;uExt_z];

%% CONTROLS  
[A, B, K, xDot0, x0, u0] = LQR_gain_selector_v2(x,t,trimpoint_struct_arr);
if runClosedLoop
    % xRef = interp1(tSpan,xRefSpan,t);
    % del_u = r' - K*del_x + del_uExt';

    % Get reference state
    v_b_0 = x0(1:3);
    angVel_0 = x0(4:6);
    q_bf_0 = [1;x0(7:9)];

    % Get delta state
    del_v_b = v_b - v_b_0;

    del_angVel = angVel - angVel_0;

    del_q_bf = q_bf - q_bf_0; % 4x1
    del_q_bf = del_q_bf(2:4); %3x1

    del_x = [del_v_b;del_angVel;del_q_bf];

    % Get delta input
    del_u = -K*del_x + del_uExt;
else
    del_u = [del_uExt;0]; % [Mroll Mpitch Myaw T]

end

%% Calc XDOT
del_xDot = A*del_x + B*del_u;
xDot = del_xDot + xDot0;

%% LOG DATA

log.v_f = v_f; % 1x3
log.rollMoment = del_u(1) + u0(1);
log.pitchMoment = del_u(2) + u0(2);
log.yawMoment = del_u(3) + u0(3);
log.thrust = del_u(4) + u0(4);

% toc

end