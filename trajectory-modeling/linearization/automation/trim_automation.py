# Call matlab from python to trim the automation data
import matlab.engine
import pandas as pd
import numpy as np
import os
import tqdm

# Read the data.
data = pd.read_csv('trim_point_data.csv').dropna()

# Test starts after the 16th row.
data = data.iloc[16:]
time = data['Time(s)'].values
vert_vel = data['Vertical Velocity (m/s)'].values
thrust = data['Thrust (N)'].values

# Get the path of linearization folder.
path = os.path.join(os.getcwd(), '..')

# Start the matlab engine.
print('Starting matlab engine...')
eng = matlab.engine.start_matlab()
eng.addpath(path)
print('Matlab engine started.')

ZStarDict = {}

for second in tqdm.tqdm(range(1, 13)):
    # Get the first index of the second.
    idx = np.where(time-0.15 >= second)[0][0] #offset by 0.15s, as the flight starts on row 16 at t = 0.15s.

    # Update the matlab files with the corresponding values.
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

%% Intermediate variables

g = 9.81; %gravity, m/s^2
Va = sqrt(x1^2 + x2^2 + x3^2); % airspeed (m/s)
alpha = atan2(x3,x1); % angle of attack (rad)
beta = asin(x2/Va); % angle of sideslip (rad)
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
FG_v = m*g*[0;0;1]; % gravity force in vehicle carried NED frame
[~, FG_b1, FG_b2, FG_b3] = parts(quatconj(q_obj)*quaternion([0;FG_v]')*q_obj); % q'*FG_v*q
FG_b = [FG_b1;FG_b2;FG_b3];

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

CD = 0.04; %rocket drag coefficient, dimensionless
Sx = 0.1; %rocket reference aerodynamic area in yz plane, m^2
Syz = 0.35; %rocket reference aerodynamic area in xy or xz plane, m^2

% aerodynamic force in body frame
FA_b = [-CD*(x1^2)*rho*Sx;
        -CD*(x2^2)*rho*Syz;
        -CD*(x3^2)*rho*Syz]; %(0.5*CD*rho*0.00487) in 3rd ele

% aerodynamic moment about CG in body frame
MA_b = [0;
        0;
        0];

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

% position eqns of motion
[~, P_v_dot1, P_v_dot2, P_v_dot3] = parts(q_obj*quaternion([0;V_b]')*quatconj(q_obj)); % P_V_dot = q_bv*V_b*q_bv'
P_v_dot = [P_v_dot1;P_v_dot2;P_v_dot3];

% stack components
%XDOT = [V_b_dot; wbe_b_dot; q_dot; P_v_dot];
XDOT = [V_b_dot; wbe_b_dot; q_dot];
end

"""
        f.write(out)

    with open(os.path.join(path, 'trim_PB_rocket_model.m'), 'w') as f:
        out = f"""
% trim_PB_rocket_model
function [XStar, UStar, f0] = trim_PB_rocket_model()
    clear
    clc
    close all

    initialization = 0;

    if (initialization == 0)
        Z_guess = zeros(13,1);

        %Initial guesses
        Z_guess(1) = {vert_vel[idx]}; %u
        Z_guess(2) = 0; %v
        Z_guess(3) = 0; %w
        Z_guess(4) = 0; %p
        Z_guess(5) = 0; %q
        Z_guess(6) = 0; %r
        Z_guess(7) = 0.7071; %q0
        Z_guess(8) = 0; %q1
        Z_guess(9) = 0.7071; %q2
        Z_guess(10) = 0; %q3
        Z_guess(11) = 0; %M_roll
        Z_guess(12) = 0; %M_pitch
        Z_guess(13) = {thrust[idx]}; %thrust in N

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
end
"""
        f.write(out)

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
Q(6) = q0dot;
Q(7) = q1dot;
Q(8) = q2dot;
Q(9) = q3dot;
Q(10) = u - {vert_vel[idx]};
Q(11) = v;
Q(12) = w;
Q(13) = p;
Q(14) = q;
Q(15) = r;
Q(16) = q0dot - 0.7071;
Q(17) = q1dot;
Q(18) = q2dot - 0.7071;
Q(19) = q3dot;
Q(20) = T - {thrust[idx]};

H = diag(ones(1,length(num_constraints))); %Should be dimensions of the number of constraints
H(20, 20) = 5; %Increase cost scalar for particular constraint if needed

f0 = Q'*H*Q; %Computer the cost function


end"""
        f.write(out)

    # Call matlab to trim the data.
    print('\nInput:', second, vert_vel[idx], thrust[idx])
    XStar, UStar, f0 = eng.trim_PB_rocket_model(nargout=3)
    ZStar = np.concatenate((XStar, UStar)).T
    ZStarDict[second] = [vert_vel[idx]*0.95] + [thrust[idx]] + ZStar[0].tolist() + [f0] # Added f0 to the end of the list to check the quality of the optimization result. 0.95 times velocity to account for Open Rocket overshooting.
    print('actual u', XStar[0][0])
    print(f'Trimmed data for {second} seconds.\n\n\n')

# Save the trimmed data.
out_data = pd.DataFrame(ZStarDict).T
col_names = ['guess u','guess thrust','actual u', 'actual v', 'actual w', 'actual p', 'actual q', 'actual r', 'actual q0', 'actual q1', 'actual q2', 'actual q3', 'actual M_roll', 'actual M_pitch', 'actual Thrust', 'Cost']
out_data.columns = col_names
out_data.to_csv('trimmed_data.csv', index=True)
