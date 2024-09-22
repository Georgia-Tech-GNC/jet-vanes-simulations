function [xdot,log] = thrust_vector(t,x,uSpan,tSpan,rkt)
%Simulates the trajectory of a thrust vectored rocket over a time
%step using flat earth assumptions. X is defined to point up through the
%nose cone.
% 
% Takes in current time, state, control inputs over time, the time
%space, and the rocket object to be simulated. 
% 
% Returns change in state with respect to time as well as a log of other
% relevant parameters.

% Model control inputs as moment wrt rocket cg


% Todo: Get attitude of rocket, calculate moments caused by rocket -> this
% will be the control inputs. So potentially UKF?

m = rkt.m;
baseIb = rkt.baseIb;
invBaseIb = rkt.invBaseIb;
airDensity = rkt.airDensity;
R = rkt.R;
g = rkt.g;


%% extract states

% Position in flat earth frame f (m)
px = x(1);
py = x(2);
pz = x(3);
p_f = [px;py;pz]

% Velocity in body frame v_b (m/s)
vx = x(4);
vy = x(5);
vz = x(6);
v_b = [vx;vy;vz];

% Unit quaternion that rotates from flat earth to body
q0 = x(7);
q1 = x(8);
q2 = x(9);
q3 = x(10);
q_bf = quatnormalize([q0 q1 q2 q3]);

% Angular velocity w.r.t flat earth frame expressed in body frame (rad/s)
wx = x(11);
wy = x(12);
wz = x(13);
wbf_b = [wx;wy;wz];

% Control input in the form of quaternion describing gimbal (rad)
% Control input in terms of input moment (N/m)
if uSpan == 0
    u1 = 0;
    u2 = 0;
    u3 = 0;
    u4 = 0;
else
    % May have to change inputs
    u1 = interp1(tSpan,uSpan(:,1),t);
    u2 = interp1(tSpan,uSpan(:,2),t);
    u3 = interp1(tSpan,uSpan(:,3),t);
    u4 = interp1(tSpan,uSpan(:,4),t);
    u = quatnormalize([u1 u2 u3 u4]); % Should be normalized already
end

%% Get intermediate values
T = get_thrust(rkt.thrust_curve, t, rkt.motor_burn_time);
CG = getCG(t);
alpha = atan2(vy,vx)

%% Gravity
FG_v = -m*g*[1;0;0];
FG_b = quat_rotate(q_bf,FG_v');
FG_b = FG_b';

%% Thrust
% Thrust force in body frame
% Assuming calculated thrust is acting in body z axis, we rotate the
% thrust vector by the input quaternion

% Make sure u is either transcribed into quat if not given in quat
FT_b = quatrotate(u,T);

% Thrust moment in body frame - assuming gimbal placed at [-R,0,0]
MT_b = cross(rkt.R,FT_b);

%% Aerodynamics
[FA_b, MA_b] = calcAeroBody(alpha,norm(v_b),airDensity,CG);

%% State derivatives
Ib = m.*baseIb;
invIb = (1/m).*invBaseIb;

% Position eqns of motion
p_f_dot = quat_rotate(quatconj(q_bf),v_b');
p_f_dot = p_f_dot';

% Velocity eqns of motion
F_b = FG_b + FT_b + FA_b;
v_b_dot = (1/m)*F_b;

% Quaternion eqns of motion
q0_dot = 0.5*(-wx*q1 - wy*q2 - wz*q3);
q1_dot = 0.5*(wx*q0 + wz*q2 - wy*q3);
q2_dot = 0.5*(wy*q0 - wz*q1 + wx*q3);
q3_dot = 0.5*(wz*q0 + wy*q1 - wx*q2);
q_bf_dot = [q0_dot;q1_dot;q2_dot;q3_dot];

% Angular velcoity eqns of motion
M_b = MT_b + MA_b;
wbf_b_dot = invIb * (M_b - cross(wbf_b, Ib*wbf_b));

% Stack components
xdot = [p_f_dot;v_b_dot;q_bf_dot;wbf_b_dot];

% Add to log
log.alpha = alpha;
log.beta = beta;
log.MT_b = MT_b';
log.cg = cg;
log.FT_b = FT_b';
log.F_b = F_b';

end












