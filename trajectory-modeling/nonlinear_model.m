function [XDOT] = nonlinear_model(t,x)
%nonlinear_model Takes in state, outputs the xdot
    % Time varying system due to varying thrust and mass

%% Extract state vector and control input
% velocity in body frame v_b (m/s)
x1 = x(1); %u
x2 = x(2); %v
x3 = x(3); %w

% angular velocity wrt earth frame expressed in body frame (rad/s)
x4 = x(4); %P
x5 = x(5); %Q
x6 = x(6); %R

% unit quat that rotates from V to B (q = q_bv)
x7 = x(7); %q0
x8 = x(8); %q1
x9 = x(9); %q2
x10 = x(10); %q3

% position expressed in earth/NED frame (m)
x11 = x(11); %PN
x12 = x(12); %PE
x13 = x(13); %PD

% jet vane deflections (rad/s)
u1 = 0;
u2 = 0;
u3 = 0;
u4 = 0;

%% Define constants
motor_burn_time = 13;
m = 30; % mass (kg)
d = 0.0787; % diameter (m)
R = d/2; % radius (m)
h = 0.864; % length (m)
r_CM = 0.36; % distance btw nozzle and CM (m)
rho = 1.225; % air density (kg/m^3)
g = 9.81; % gravity (m/s^2)

%% Time varying values
T = get_thrust(rkt.thrust_curve, t, motor_burn_time); %get thrust based on thrust curve, elapsed time, and motor burn time

%% Intermediate variables
Va = sqrt(x1^2 + x2^2 + x3^2); % airspeed (m/s)
alpha = atan2(x3,x1); % angle of attack (rad)
beta = asin(x2/Va); % angle of sideslip (rad)
Q = 0.5*rho*Va^2;  % dynamic pressure (Pa)

V_b = [x1;x2;x3]; % velocity in body frame (m/s)
wbe_b = [x4;x5;x6]; % angular velocity wrt earth frame expressed in body frame (rad/s)
q = [x7;x8;x9;x10]; % quaternion in vector form
quat = quaternion(q'); % quaternion in quat object form

%% Aerodynamic coefficients
%CL = a1*alpha; % coefficient of lift
%CY = a1*beta;  % coefficient of sideforce
CD = 0.31; % coefficient of drag

%CR = 0; % coefficient of rolling moment
%CM = a2*alpha; % coefficient of pitching moment
%CN = a2*beta; % coefficient of yawing moment

%% Gravity force

% gravity force in vehicle carried NED frame
FG_v = m*g*[0;0;1];
[~, FG_b1, FG_b2, FG_b3] = parts(quatconj(quat)*quaternion([0;FG_v]')*quat); % q'*FG_v*q
FG_b = [FG_b1;FG_b2;FG_b3];

%% Thrust forces and moments
%thrust force in body frame
FT_b = [T;
        0.25*T*(u1+u3);
        0.25*T*(u2+u4)];

%thrust moment in body frame
MT_b = [(T/4)*(R/4)*(-u1+u2+u3-u4);
        (T/4)*r_CM*(u2+u4);
        -(T/4)*r_CM*(u1+u3)];

%% Aerodynamic forces and moments
% aerodynamic force in body frame
FA_b = [0;
        0;
        0]; %(0.5*CD*rho*0.00487) in 3rd ele

% aerodynamic moment about CG in body frame
MA_b = [0;
        0;
        0];

%% State derivatives
% moment of inertia (kgm^2)
Ib = m*[0.00077421 0 0;
        0 0.0626 0;
        0 0 0.0626];
invIb = (1/m)*[1291.6 0 0;
               0 16.0 0;
               0 0 16.0];

% uvw eqns of motion
F_b = FG_b + FT_b + FA_b;
V_b_dot = (1/m)*F_b;% - cross(wbe_b, V_b);

% pqr eqns of motion
M_b = MT_b + MA_b;
wbe_b_dot = invIb * (M_b - cross(wbe_b, Ib*wbe_b));

% quaternion eqns of motion
omega = [0 -x4 -x5 -x6;
         x4 0 x6 -x5;
         x5 -x6 0 x4;
         x6 x5 -x4 0];
q_dot = 0.5 .* omega * q;

% position eqns of motion
[~, P_v_dot1, P_v_dot2, P_v_dot3] = parts(quat*quaternion([0;V_b]')*quatconj(quat)); % P_V_dot = q_bv*V_b*q_bv'
P_v_dot = [P_v_dot1;P_v_dot2;P_v_dot3];

% stack components
XDOT = [V_b_dot; wbe_b_dot; q_dot; P_v_dot];

end