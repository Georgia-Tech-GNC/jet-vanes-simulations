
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
M_yaw = Z(12);
M_yaw = Z(12);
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

num_constraints = 18; %Let the number of constraints happen here
num_constraints = 18; %Let the number of constraints happen here
Q = ones(num_constraints, 1);
Q(1) = u - 200;
Q(2) = v;
Q(3) = w;
Q(4) = p;
Q(5) = q;
Q(6) = r;
Q(7) = q0 - 1;
Q(8) = q1;
Q(9) = q2;
Q(10) = q3;
Q(11) = M_roll;
Q(12) = M_yaw;
Q(13) = T - 1500;
Q(14) = vdot;
Q(15) = wdot;
Q(16) = pdot;
Q(17) = rdot;
Q(18) = sqrt(q0^2 + q1^2 + q2^2 + q3^2) - 1;

one_vec = ones(1, num_constraints);
H = diag(one_vec); %Should be dimensions of the number of constraints
one_vec = ones(1, num_constraints);
H = diag(one_vec); %Should be dimensions of the number of constraints

f0 = Q'*H*Q; %Compute the cost function
f0 = Q'*H*Q; %Compute the cost function


end

