%% Script to Evaluate the matrices E, A', and B' to generate a generalized rocket linear systems


%% New Script - All States, Unsimplified
sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3

F_Abx = (33.0675*rho*(u^2 + v^2 + w^2)*atan(v/u)*sin(atan(v/u)))/(3.59306 + sqrt(1 - (8.94*(10^-6)*(u^2 + v^2 + w^2)))) - rho*(u^2 + v^2 + w^2)*cos(atan(v/u))*(11.6368*atan(v/u)*atan(v/u) + 0.1954);

F_Aby = (-33.0675*rho*(u^2 + v^2 + w^2)*atan(v/u)*cos(atan(v/u)))/(3.59306 + sqrt(1 - (8.94*(10^-6)*(u^2 + v^2 + w^2)))) - rho*(u^2 + v^2 + w^2)*sin(atan(v/u))*(11.6368*atan(v/u)*atan(v/u) + 0.1954);

F_Abz = 0;

F_gbx = m*g*(1 - 2*(q0^2 + q1^2));
F_gby = -2*m*g*(q1*q2 + q0*q3);
F_gbz = -2*m*g*(q1*q3 - q0*q2);

F_T = [u3; 0; 0];

w_cross_V = [r*v - q*w;
             p*w - r*u;
             q*u - p*v];

% Don't uncomment the below lines, they are for reference only!

%udot = (1/m)*(F_Abx + F_gbx + F_T(1) + w_cross_V(1))
%vdot = (1/m)*(F_Aby + F_gby + F_T(2) + w_cross_V(2))
%wdot = (1/m)*(F_Abz + F_gbz + F_T(3) + w_cross_V(3))

%q0dot = 0.5*(-p*q1 - q*q2 - r*q3)
%q1dot = 0.5*(p*q0 + r*q2 - q*q3)
%q2dot = 0.5*(q*q0 -r*q1 + p*q3)
%q3dot = 0.5*(r*q0 + q*q1 - p*q2)

%pdot = (u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx)
%qdot = (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy)
%rdot = ((76.588 ./ pi) .* rho .* (u.^2 + v.^2 + w.^2) .* atan(v ./ u) .* (4.1241 ./ (27.81553 + 16.8310 .* sqrt(1 - 8.939 .* 10.^-6 .* (u.^2 + v.^2 + w.^2))) - (0.0252 ./ pi) .* atan(v ./ u) + 0.01273) - p .* q .* (Iyy - Ixx)) .* (1 ./ Izz)

F = [(1/m)*(F_Abx + F_gbx + F_T(1) + w_cross_V(1)) - udot,
     (1/m)*(F_Aby + F_gby + F_T(2) + w_cross_V(2)) - vdot,
     (1/m)*(F_Abz + F_gbz + F_T(3) + w_cross_V(3)) - wdot,
     (u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx) - pdot,
     (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy) - qdot,
     ((76.588/pi)*rho*(u^2+v^2+w^2)*atan(v/u)*(4.1241/(27.81553+16.8310*sqrt(1-8.939*10^-6*(u^2+v^2+w^2)))-(0.0252/pi)*atan(v/u)+0.01273)-p*q*(Iyy-Ixx))*(1/Izz)-rdot,
     0.5*(-p*q1 - q*q2 - r*q3) - q0dot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

%Define what the derivatives are being taken with respect to

xdot = [udot, vdot, wdot, pdot, qdot, rdot, q0dot, q1dot, q2dot, q3dot];
x = [u, v, w, p, q, r, q0, q1, q2, q3];
u = [u1, u2, u3];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*(inv(E))*A_prime
B = -1*(inv(E))*B_prime

% Then delta_xdot = A*delta_x + B*delta_u

%% New Script with All States, Simplified (arctan, sin, cos, and magnitude assumptions)

sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3

% Don't uncomment the below lines, they are for reference only!

%udot = (1/m)*(F_Abx + F_gbx + F_T(1) + w_cross_V(1))
%vdot = (1/m)*(F_Aby + F_gby + F_T(2) + w_cross_V(2))
%wdot = (1/m)*(F_Abz + F_gbz + F_T(3) + w_cross_V(3))

%q0dot = 0.5*(-p*q1 - q*q2 - r*q3)
%q1dot = 0.5*(p*q0 + r*q2 - q*q3)
%q2dot = 0.5*(q*q0 -r*q1 + p*q3)
%q3dot = 0.5*(r*q0 + q*q1 - p*q2)

%pdot = (u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx)
%qdot = (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy)
%rdot = ((76.588 ./ pi) .* rho .* (u.^2 + v.^2 + w.^2) .* atan(v ./ u) .* (4.1241 ./ (27.81553 + 16.8310 .* sqrt(1 - 8.939 .* 10.^-6 .* (u.^2 + v.^2 + w.^2))) - (0.0252 ./ pi) .* atan(v ./ u) + 0.01273) - p .* q .* (Iyy - Ixx)) .* (1 ./ Izz)

F = [(1/m)*(rho*(u^2+v^2+w^2)*(-4.4378*(v^2/u^2) - 0.1954) + m*g*(1-2*(q0^2+q1^2)) + u3) + r*v - q*w - udot,
     (1/m)*(rho*(u^2+v^2+w^2)*(v/u)*(-11.6368*(v^2/u^2)-7.3944) - 2*m*g*(q1*q2 + q0*q3)) + p*w - r*u - vdot,
     -2*g*(q1*q3 - q0*q2) + q*u - p*v - wdot,
     (u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx) - pdot,
     (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy) - qdot,
     (1/Izz)*(2.5622*rho*(u^2+v^2+w^2)*(v/u) - p*q*(Iyy - Ixx)) - rdot,
     0.5*(-p*q1 - q*q2 - r*q3) - q0dot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

%Define what the derivatives are being taken with respect to

xdot = [udot, vdot, wdot, pdot, qdot, rdot, q0dot, q1dot, q2dot, q3dot];
x = [u, v, w, p, q, r, q0, q1, q2, q3];
u = [u1, u2, u3];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*(inv(E))*A_prime
B = -1*(inv(E))*B_prime

% Then delta_xdot = A*delta_x + B*delta_u

%% New Script with Only Attitude States, Simplified

sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3

% Don't uncomment the below lines, they are for reference only!

%udot = (1/m)*(F_Abx + F_gbx + F_T(1) + w_cross_V(1))
%vdot = (1/m)*(F_Aby + F_gby + F_T(2) + w_cross_V(2))
%wdot = (1/m)*(F_Abz + F_gbz + F_T(3) + w_cross_V(3))

%q0dot = 0.5*(-p*q1 - q*q2 - r*q3)
%q1dot = 0.5*(p*q0 + r*q2 - q*q3)
%q2dot = 0.5*(q*q0 -r*q1 + p*q3)
%q3dot = 0.5*(r*q0 + q*q1 - p*q2)

%pdot = (u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx)
%qdot = (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy)
%rdot = ((76.588 ./ pi) .* rho .* (u.^2 + v.^2 + w.^2) .* atan(v ./ u) .* (4.1241 ./ (27.81553 + 16.8310 .* sqrt(1 - 8.939 .* 10.^-6 .* (u.^2 + v.^2 + w.^2))) - (0.0252 ./ pi) .* atan(v ./ u) + 0.01273) - p .* q .* (Iyy - Ixx)) .* (1 ./ Izz)

F = [(u1 - q .* r .* (Izz - Iyy)) .* (1 ./ Ixx) - pdot,
     (u2 - p .* r .* (Izz - Ixx)).* (1 ./ Iyy) - qdot,
     (1/Izz)*(2.5622*rho*(u^2+v^2+w^2)*(v/u) - p*q*(Iyy - Ixx)) - rdot,
     0.5*(-p*q1 - q*q2 - r*q3) - q0dot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

%Define what the derivatives are being taken with respect to

xdot = [pdot, qdot, rdot, q0dot, q1dot, q2dot, q3dot];
x = [p, q, r, q0, q1, q2, q3];
u = [u1, u2];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*(inv(E))*A_prime
B = -1*(inv(E))*B_prime

% Then delta_xdot = A*delta_x + B*delta_u



%% 9/15 Work Session Confirmed Correct Math

% u_dot = (1/m) * (((1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) * (v/u) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) + m * g * (1 - 2 * (q0^2 + q1^2)) + 0.92 * u3) + r * v - q * w;
% v_dot = (1/m) * (((-1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) * (v/u) - 2 * m * g * (q1 * q2 + q0 * q3)) + p * w - r * u;
% w_dot = -2 * g * (q1 * q3 - q0 * q2) + q * u - p * v;
% 
% p_dot = (1/Ixx) * (u1 + q * r * (Iyy - Izz));
% q_dot = (1/Iyy) * (p * r * (Izz - Ixx));
% r_dot = (1/Izz) * (rho * (u^2 + v^2 + w^2) * ((3.1357 * (v/u))/(27.81553 + 16.834 * sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))+0.00968 * (v/u)) + u2 + p * q * (Ixx - Iyy));
% 
% q0dot = 0.5*(-p*q1 - q*q2 - r*q3);
% q1dot = 0.5*(p*q0 + r*q2 - q*q3);
% q2dot = 0.5*(q*q0 -r*q1 + p*q3);
% q3dot = 0.5*(r*q0 + q*q1 - p*q2);

sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3 u4

F = [(1/m)*(1.028*rho*(u^2+v^2+w^2)*(v/u)*(v/u)/(3.59306+sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) - (0.36181*(v/u)*(v/u) + 6.60692*(10^-3))*rho*(u^2+v^2+w^2) + m*g*(1-2*(q0^2+q1^2)) + 0.92*u4) + r*v - q*w - udot,
    (1/m)*(1.028*rho*(u^2+v^2+w^2)*(v/u)/(3.59306+sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) - (0.36181*(v/u)*(v/u) + 6.60692*(10^-3))*rho*(u^2+v^2+w^2)*(v/u) - 2*m*g*(q1*q2 + q0*q3)) + p*w - r*u - vdot,
    -2*g*(q1*q3 - q0*q2) + q*u - p*v - wdot,
    (1/Ixx)*(u1 + q*r*(Iyy - Izz)) - pdot,
    (1/Iyy)*(u2 + p*r*(Izz - Ixx)) - qdot,
    (1/Izz)*(rho*(u^2+v^2+w^2)*((3.1357*(v/u))/(27.81553+16.834*sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) + 0.00968*(v/u)) + u3 + p*q*(Ixx - Iyy)) - rdot,
     0.5*(-p*q1 - q*q2 - r*q3) - q0dot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

xdot = [udot, vdot, wdot, pdot, qdot, rdot, q0dot, q1dot, q2dot, q3dot];
x = [u, v, w, p, q, r, q0, q1, q2, q3];
u = [u1, u2, u3, u4];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*E*A_prime % NOTE: The actual formula is -1*inv(E)*A_prime and same for B_prime, however, 
% inv(E) was returning a diagonal matrix of negative infinities. In other
% sections, it was not. This was weird, and because E is a diagonal with
% all -1's, inv(E) = E, so it is just left as -1*E*A_prime
B = -1*E*B_prime

% Then delta_xdot = A*delta_x + B*delta_u



%% Confirmed Correct Math, Reduce Number of States

% u_dot = (1/m) * (((1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) * (v/u) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) + m * g * (1 - 2 * (q0^2 + q1^2)) + 0.92 * u3) + r * v - q * w;
% v_dot = (1/m) * (((-1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) * (v/u) - 2 * m * g * (q1 * q2 + q0 * q3)) + p * w - r * u;
% w_dot = -2 * g * (q1 * q3 - q0 * q2) + q * u - p * v;
% 
% p_dot = (1/Ixx) * (u1 + q * r * (Iyy - Izz));
% q_dot = (1/Iyy) * (p * r * (Izz - Ixx));
% r_dot = (1/Izz) * (rho * (u^2 + v^2 + w^2) * ((3.1357 * (v/u))/(27.81553 + 16.834 * sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))+0.00968 * (v/u)) + u2 + p * q * (Ixx - Iyy));
% 
% q0dot = 0.5*(-p*q1 - q*q2 - r*q3);
% q1dot = 0.5*(p*q0 + r*q2 - q*q3);
% q2dot = 0.5*(q*q0 -r*q1 + p*q3);
% q3dot = 0.5*(r*q0 + q*q1 - p*q2);

sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3 u4

F = [(1/m)*(1.028*rho*(u^2+v^2+w^2)*(v/u)*(v/u)/(3.59306+sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) - (0.36181*(v/u)*(v/u) + 6.60692*(10^-3))*rho*(u^2+v^2+w^2) + m*g*(1-2*(q0^2+q1^2)) + 0.92*u4) + r*v - q*w - udot,
    (1/m)*(1.028*rho*(u^2+v^2+w^2)*(v/u)/(3.59306+sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) - (0.36181*(v/u)*(v/u) + 6.60692*(10^-3))*rho*(u^2+v^2+w^2)*(v/u) - 2*m*g*(q1*q2 + q0*q3)) + p*w - r*u - vdot,
    -2*g*(q1*q3 - q0*q2) + q*u - p*v - wdot,
    (1/Ixx)*(u1 + q*r*(Iyy - Izz)) - pdot,
    (1/Iyy)*(u2 + p*r*(Izz - Ixx)) - qdot,
    (1/Izz)*(rho*(u^2+v^2+w^2)*((3.1357*(v/u))/(27.81553+16.834*sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) + 0.00968*(v/u)) + u3 + p*q*(Ixx - Iyy)) - rdot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

xdot = [udot, vdot, wdot, pdot, qdot, rdot, q1dot, q2dot, q3dot];
x = [u, v, w, p, q, r, q1, q2, q3];
u = [u1, u2, u3, u4];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*E*A_prime % NOTE: The actual formula is -1*inv(E)*A_prime and same for B_prime, however, 
% inv(E) was returning a diagonal matrix of negative infinities. In other
% sections, it was not. This was weird, and because E is a diagonal with
% all -1's, inv(E) = E, so it is just left as -1*E*A_prime
B = -1*E*B_prime

% Then delta_xdot = A*delta_x + B*delta_u
%%
sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3

F = [(1/Ixx)*(u1 + q*r*(Iyy - Izz)) - pdot,
    (1/Iyy)*(p*r*(Izz - Ixx)) - qdot,
    (1/Izz)*(rho*(u^2+v^2+w^2)*((3.1357*(v/u))/(27.81553+16.834*sqrt(1-8.94*(10^-6)*(u^2+v^2+w^2))) + 0.00968*(v/u)) + u2 + p*q*(Ixx - Iyy)) - rdot,
     0.5*(-p*q1 - q*q2 - r*q3) - q0dot,
     0.5*(p*q0 + r*q2 - q*q3) - q1dot,
     0.5*(q*q0 - r*q1 + p*q3) - q2dot,
     0.5*(r*q0 + q*q1 - p*q2) - q3dot];

xdot = [pdot, qdot, rdot, q0dot, q1dot, q2dot, q3dot];
x = [p, q, r, q0, q1, q2, q3];
u = [u1, u2];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*E*A_prime % NOTE: The actual formula is -1*inv(E)*A_prime and same for B_prime, however, 
% inv(E) was returning a diagonal matrix of negative infinities. In other
% sections, it was not. This was weird, and because E is a diagonal with
% all -1's, inv(E) = E, so it is just left as -1*E*A_prime
B = -1*E*B_prime

% Then delta_xdot = A*delta_x + B*delta_u

%% Reduced model with only controllable states and no fake pitch

% u_dot = (1/m) * (((1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) * (v/u) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) + m * g * (1 - 2 * (q0^2 + q1^2)) + 0.92 * u3) + r * v - q * w;
% v_dot = (1/m) * (((-1.028 * rho * (u^2 + v^2 + w^2) * (v/u))/(3.59306 + sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))) - (0.36181 * (v/u)^2 + 6.0692e-3) * rho * (u^2 + v^2 + w^2) * (v/u) - 2 * m * g * (q1 * q2 + q0 * q3)) + p * w - r * u;
% w_dot = -2 * g * (q1 * q3 - q0 * q2) + q * u - p * v;
% 
% p_dot = (1/Ixx) * (u1 + q * r * (Iyy - Izz));
% q_dot = (1/Iyy) * (p * r * (Izz - Ixx));
% r_dot = (1/Izz) * (rho * (u^2 + v^2 + w^2) * ((3.1357 * (v/u))/(27.81553 + 16.834 * sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))+0.00968 * (v/u)) + u2 + p * q * (Ixx - Iyy));
% 
% q0dot = 0.5*(-p*q1 - q*q2 - r*q3);
% q1dot = 0.5*(p*q0 + r*q2 - q*q3);
% q2dot = 0.5*(q*q0 -r*q1 + p*q3);
% q3dot = 0.5*(r*q0 + q*q1 - p*q2);

sympref("FloatingPointOutput",true);
syms rho m g Ixx Iyy Izz

syms u v w p q r q0 q1 q2 q3
syms udot vdot wdot pdot qdot rdot q0dot q1dot q2dot q3dot

syms u1 u2 u3

F = [(1/Ixx) * (u1 + q * r * (Iyy - Izz)) - pdot,
    (1/Izz) * (rho * (u^2 + v^2 + w^2) * ((3.1357 * (v/u))/(27.81553 + 16.834 * sqrt(1-8.94e-6 * (u^2 + v^2 + w^2)))+0.00968 * (v/u)) + u2 + p * q * (Ixx - Iyy)) - rdot,
    0.5*(p*q0 + r*q2 - q*q3) - q1dot,
    0.5*(r*q0 + q*q1 - p*q2) - q3dot];

xdot = [pdot, rdot, q1dot, q3dot];
x = [p, r, q1, q3];
u = [u1, u2];

% Find E, A', and B'

E = jacobian(F, xdot)
A_prime = jacobian(F, x)
B_prime = jacobian(F, u)

% Find A, B

A = -1*E*A_prime % NOTE: The actual formula is -1*inv(E)*A_prime and same for B_prime, however, 
% inv(E) was returning a diagonal matrix of negative infinities. In other
% sections, it was not. This was weird, and because E is a diagonal with
% all -1's, inv(E) = E, so it is just left as -1*E*A_prime
B = -1*E*B_prime


%% Old Script

% % State variable derivatives
% 
% syms x1dot x2dot x3dot x4dot x5dot x6dot x7dot x8dot x9dot x10dot
% 
% % State variables
% 
% syms x1 x2 x3 x4 x5 x6 x7 x8 x9 x10
% 
% % Control inputs (u3 = thrust, not actually a control input but dynamically
% % needs to be considered as one)
% 
% syms u1 u2 u3
% 
% % Variables that vary with trim point parameters
% 
% syms m g Ixx Iyy Izz
% 
% % Variables that need to be later evaluated in terms of state variables
% 
% syms FAxb FAyb FAzb MAxb MAyb MAzb
% 
% 
% % Define the system of equations
% 
% F = [FAxb/m + u3/m + 2*g*x8*x10 - 2*g*x7*x9 - x5*x3 + x2*x6 - x1dot,
%      FAyb/m + 2*g*x7*x8 + 2*g*x9*x10 - x1*x6 + x3*x4 - x2dot,
%      FAzb/m + g*x7*x7 - g*x8*x8 - g*x9*x9 + g*x10*x10 - x2*x4 + x1*x5 - x3dot,
%      MAxb/Ixx + u1/Ixx - x5*x6*(Izz - Iyy)/Ixx - x4dot,
%      MAyb/Iyy + u2/Iyy - x4*x6*(Ixx - Izz)/Iyy - x5dot,
%      MAzb/Izz - x4*x5*(Iyy - Ixx)/Izz - x6dot,
%      -x4*x8/2 - x5*x9/2 - x6*x10/2 - x7dot,
%      x4*x7/2 + x6*x9/2 - x5*x10/2 - x8dot,
%      x5*x7/2 - x6*x8/2 + x4*x10/2 - x9dot,
%      x6*x7/2 + x5*x8/2 - x4*x9/2 - x10dot];
% 
% 
% 
% %Define what the derivatives are being taken with respect to
% 
% xdot = [x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot, x9dot, x10dot];
% x = [x1 x2 x3 x4 x5 x6 x7 x8 x9 x10];
% u = [u1 u2 u3];
% 
% 
% % Find the matrix E
% 
% E = jacobian(F, xdot)
% 
% % Find the matrix A'
% 
% A_prime = jacobian(F, x)
% 
% % Find the matrix B'
% 
% B_prime = jacobian(F, u)
% 
% 
% 
% % Linearized form of the system
% A = -1*(inv(E))*A_prime
% B = -1*(inv(E))*B_prime
% 
% % Then delta_xdot = A*delta_x + B*delta_u



