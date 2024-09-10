import os

def edit_PB_rocket_model(path, second):
    with open(os.path.join(path, 'PB_rocket_model.m'), 'w') as f:
        out = f"""

function [XDOT]= PB_rocket_model(x,u)
%Takes in state (x,u), outputs the xdot
    % Time varying system due to varying thrust and mass
trim_point_time = {second}; %Set the second for which you are finding the trim point for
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

% jet vane deflections (rad/s)
u1 = u(1); %M_roll
u2 = u(2); %M_pitch

% thrust (considered a control input)
u3 = u(3); %Thrust, N

%% Time/altitude varying values
if (trim_point_time <= 8)
    rho = 1.15598;%density at 600 m above sea level
else
    rho = 1.06862; %density at 1400 m above sea level
end


m = get_mass(trim_point_time); %mass, kg

[Ixx, Iyy, Izz] = get_inertias(trim_point_time);
Ib = [Ixx 0 0;
        0 Iyy 0;
        0 0 Izz]; %Inertia matrix, assumed to be diagonal.
invIb = inv(Ib);

CG0 = 2.433;
finalCG = 2.34;
burn_time = 13.1;
CG = CG0 - ((CG0 - finalCG)/burn_time) * trim_point_time;

alpha = atan2(x2,x1); % angle of attack (rad)
beta = atan2(x3,(x1^2 + x2^2)^0.5); % angle of sideslip (rad)

%% Intermediate variables

g = 9.81; %gravity, m/s^2
Va = sqrt(x1^2 + x2^2 + x3^2); % airspeed (m/s)
%alpha = atan2(x3,x1); % angle of attack (rad)
%beta = asin(x2/Va); % angle of sideslip (rad)
Q = 0.5*rho*Va^2;  % dynamic pressure (Pa)

V_b = [x1;x2;x3]; % velocity in body frame (m/s)
wbe_b = [x4;x5;x6]; % angular velocity wrt earth frame expressed in body frame (rad/s)
q = [x7;x8;x9;x10]; % quaternion in vector form
q_obj = quaternion(q'); % quaternion in quat object form

%% Aerodynamic coefficients
%CL = a1*alpha; % coefficient of lift
%CY = a1*beta;  % coefficient of sideforce
CD = 0.31; % coefficient of drag

%CR = 0; % coefficient of rolling moment
%CM = a2*alpha; % coefficient of pitching moment
%CN = a2*beta; % coefficient of yawing moment

%% Gravity force
FG_v = -m*g*[1;0;0]; % gravity force in vehicle carried frame (aligned with flat earth frame)
q_bf = [x7 x8 x9 x10];
q_bf = quatnormalize(q_bf);
FG_b = quat_rotate(q_bf,FG_v'); % parts(quatconj(q_obj)*quaternion([0;FG_v]')*q_obj);
FG_b = FG_b';

%% Thrust forces and moments
%thrust force in body frame
FT_b = [0.92*u3;
        0;
        0];

%thrust moment in body frame
MT_b = [0;
        0;
        0];

%% Aerodynamic forces and moments

[FA_b, MA_b] = calcAeroBody(alpha,norm(V_b),rho,CG);

%% Control input moments

M_roll = u1; %Nm
% F_roll = M_roll/r_vane_to_rocket_x_axis

M_pitch = u2; %Nm
% F_pitch = M_roll/r_vane_to_CG

M_u = [M_roll;
       M_pitch;
       0];

%% State derivatives

% uvw eqns of motion
F_b = FG_b + FT_b + FA_b;
V_b_dot = (1/m)*F_b - cross(wbe_b, V_b);

% pqr eqns of motion
M_b = MT_b + MA_b + M_u;
wbe_b_dot = invIb * (M_b - cross(wbe_b, Ib*wbe_b));

% quaternion eqns of motion
omega = [0 -x4 -x5 -x6;
         x4 0 x6 -x5;
         x5 -x6 0 x4;
         x6 x5 -x4 0];
q_dot = 0.5 .* omega * q;

% stack components
XDOT = [V_b_dot; wbe_b_dot; q_dot];
end

"""
        f.write(out)

def edit_trim_PB_rocket_model(path, second, variation, u, q, q0, q2, pitch_moment, thrust):
    with open(os.path.join(path, 'trim_PB_rocket_model.m'), 'w') as f:
        out = f"""
% trim_PB_rocket_model

clear
clc
close all

initialization = 0;

if (initialization == 0)
    Z_guess = zeros(13,1);

    %Initial guesses
    Z_guess(1) = {u}; %u
    Z_guess(2) = 0; %v
    Z_guess(3) = 0; %w
    Z_guess(4) = 0; %p
    Z_guess(5) = {q}; %q
    Z_guess(6) = 0; %r
    Z_guess(7) = {q0}; %q0
    Z_guess(8) = 0; %q1
    Z_guess(9) = {q2}; %q2
    Z_guess(10) = 0; %q3
    Z_guess(11) = 0; %M_roll
    Z_guess(12) = {pitch_moment}; %M_pitch
    Z_guess(13) = {thrust}; %thrust in N

else
    load trim_values_trimpoint_id
    Z_guess = [XStar;UStar];
end

[ZStar, f0] = fminsearch('cost_PB_rocket_model',Z_guess,...
    optimset('TolX',1e-10,'MaxFunEvals',10000,'MaxIter',10000));

XStar = ZStar(1:10);
UStar = ZStar(11:13);

%Verify that this satisfies constraints
XdotStar = PB_rocket_model(XStar, UStar);
%Other constraints

save trim_values_trimpoint_id XStar UStar
"""
        f.write(out)

def edit_cost_PB_rocket_model(path, second, variation, u , q0, q2, q, thrust):
    if (second == 7 or second == 8) and ((variation >= 8 and variation <= 14) or (variation >= 22 and variation <= 28)):
        with open(os.path.join(path, 'cost_PB_rocket_model.m'), 'w') as f:
            out = f"""
function [f0]= cost_PB_rocket_model(Z)

%% Sort Z vector into respective elements

X = Z(1:10);
U = Z(11:13);

u = Z(1);
v = Z(2);
w = Z(3);
p = Z(4);
q = Z(5);
r = Z(6);
q0 = Z(7);
q1 = Z(8);
q2 = Z(9);
q3 = Z(10);

M_roll = Z(11);
M_pitch = Z(12);
T = Z(13);

xdot = PB_rocket_model(X,U); %Find rate of change of states with dynamic model

udot = xdot(1);
vdot = xdot(2);
wdot = xdot(3);
pdot = xdot(4);
qdot = xdot(5);
rdot = xdot(6);
q0dot = xdot(7);
q1dot = xdot(8);
q2dot = xdot(9);
q3dot = xdot(10);

%% Set up the cost function

num_constraints = 16; %Let the number of constraints happen here

Q = ones(num_constraints, 1);
Q(1) = vdot;
Q(2) = wdot;
Q(3) = pdot;
Q(4) = rdot;
Q(5) = q0 - {q0};
Q(6) = q1;
Q(7) = q2 - {q2};
Q(8) = q3;
Q(9) = u - {u};
Q(10) = v;
Q(11) = w;
Q(12) = p;
Q(13) = q - {q};
Q(14) = r;
Q(15) = T - {thrust};
Q(16) = M_roll;

H = diag(ones(1,length(num_constraints))); %Should be dimensions of the number of constraints
f0 = Q'*H*Q; %Computer the cost function

end
"""
            f.write(out)

    else:
        with open(os.path.join(path, 'cost_PB_rocket_model.m'), 'w') as f:
            out = f"""
function [f0]= cost_PB_rocket_model(Z)

%% Sort Z vector into respective elements

X = Z(1:10);
U = Z(11:13);

u = Z(1);
v = Z(2);
w = Z(3);
p = Z(4);
q = Z(5);
r = Z(6);
q0 = Z(7);
q1 = Z(8);
q2 = Z(9);
q3 = Z(10);

M_roll = Z(11);
M_pitch = Z(12);
T = Z(13);

xdot = PB_rocket_model(X,U); %Find rate of change of states with dynamic model

udot = xdot(1);
vdot = xdot(2);
wdot = xdot(3);
pdot = xdot(4);
qdot = xdot(5);
rdot = xdot(6);
q0dot = xdot(7);
q1dot = xdot(8);
q2dot = xdot(9);
q3dot = xdot(10);

%% Set up the cost function

num_constraints = 20; %Let the number of constraints happen here

Q = ones(num_constraints, 1);
Q(1) = vdot;
Q(2) = wdot;
Q(3) = pdot;
Q(4) = qdot;
Q(5) = rdot;
Q(6) = q0 - {q0};
Q(7) = q1;
Q(8) = q2 - {q2};
Q(9) = q3;
Q(10) = u - {u};
Q(11) = v;
Q(12) = w;
Q(13) = p;
Q(14) = q;
Q(15) = r;
Q(16) = q0dot;
Q(17) = q1dot;
Q(18) = q2dot;
Q(19) = q3dot;
Q(20) = T - {thrust};

H = diag(ones(1,length(num_constraints))); %Should be dimensions of the number of constraints
f0 = Q'*H*Q; %Computer the cost function
end
"""
            f.write(out)
    