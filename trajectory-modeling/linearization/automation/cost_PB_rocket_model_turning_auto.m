
function [f0]= cost_PB_rocket_model_turning_auto(Z, info)

%% Sort Z vector into respective elements
t = info(1);              % Time     
u_table = info(2);        % u_table
r_table = info(3);        % r_table
q0_table = info(4);       % q0_table
q3_table = info(5);       % q3_table
yaw_table = info(6);      % yaw_table
thrust_table = info(7);   % thrust_table


X = Z(1:10);  % State variables now start at Z(1)

U = Z(11:13);  % Control variables now start at Z(11)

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
T = Z(13);  

xdot = PB_rocket_model_auto(X,U,t); %Find rate of change of states with dynamic model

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

num_constraints = 18; % Let the number of constraints happen here
Q = ones(num_constraints, 1);
Q(1) = u - u_table;
Q(2) = 0; % v;
Q(3) = w;
Q(4) = p;
Q(5) = q;
Q(6) = r - r_table;
Q(7) = q0 - q0_table;
Q(8) = q1;
Q(9) = q2;
Q(10) = q3 - q3_table;
Q(11) = M_roll;
Q(12) = M_yaw - yaw_table;
Q(13) = T - thrust_table;
Q(14) = 0; % vdot;
Q(15) = wdot;
Q(16) = pdot;
Q(17) = qdot;
Q(18) = sqrt(q0^2 + q1^2 + q2^2 + q3^2) - 1;

one_vec = ones(1, num_constraints);
H = diag(one_vec); % Should be dimensions of the number of constraints
H(4,4) = 1000;
H(6,6) = 1000;
H(7,7) = 1000;
H(8,8) = 1000;
H(9,9) = 1000;
H(10,10) = 1000;

f0 = Q' * H * Q; % Compute the cost function

end
