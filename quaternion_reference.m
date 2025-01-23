%% Quick reference on how to work with quaternions for ADCS applications.
clear;clc;close all

%% Consider the gravity vector expressed in the following frames
g = 9.807;
g_NED = [0;0;g]; % NED frame
g_f = [-g;0;0]; % flat earth frame

%% One way to construct a quaternion that rotates between two known frames 
% such as the NED to the flat earth frame is by defining a ZYX euler angle 
% sequence, then converting to a quaternion. This process will guarantee a 
% unique singular quaternion solution.

% Notation thing: q_ab
% = quaternion of a with respect to b
% = quaternion rotation from b to a

yaw = 0 * (pi/180);
pitch = 90 * (pi/180);
roll = 0 * (pi/180);
q_fn = eul2quat([yaw,pitch,roll]); % quaternion from NED (n) to flat earth (f)

% Validate the quaternion rotation:
% "v_f = conj(q_fn) * v_n * q_fn"
g_f_expected = quat_rotate(q_fn,g_NED')

% Try it the other way around:
q_nf = quatconj(q_fn);
g_NED_expected = quat_rotate(q_nf,g_f')

%% Now lets assume the rocket body is tilted 5 degrees on the launchpad
yaw = 0 * (pi/180);
pitch = 5 * (pi/180);
roll = 0 * (pi/180);
q_bf = eul2quat([yaw,pitch,roll]); % quaternion from flat earth (f) to body (f)

% Calculate gravity in body frame
g_b = quat_rotate(q_bf,g_f')

% This makes sense. A positive pitch means the z-axis rotates a little bit 
% to point upward, leading to a negative component of gravity along it. As 
% pitch increases, this component will get increasingly more negative.

%% We can perform successive quaternion rotations using quaternion multiplication
% q_ac = q_ab * q_bc

% So, another way to get gravity in body frame is:
q_bn = quatmultiply(q_bf,q_fn);
g_b_expected = quat_rotate(q_bn,g_NED')

%% We can also use quaternion rotation matrices to do the same thing
R_bf = quat2rotmat(q_bn);
g_b_expected2 = R_bf * g_NED

%% TODO
% simulate basic rotation using quaternion kinematics
