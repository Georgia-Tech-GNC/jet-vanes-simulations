%% Script to Take In Excel Sheet of trim points to produce an array of structs with A, B matrices and trim values, for dynamics only
%% Rocket values

burn_time = 13.1; %seconds
g = 9.81;

Ixx_0 = 0.2109; %all inertias in kg*m^2 units
Ixx_f = 0.2036;

Iyy_0 = 21.12;
Iyy_f = 18.99;

Izz_0 = 21.12;
Izz_f = 18.99;

m_0 = 38.87; % kg
m_f = 30.96;

%%
tps = readtable("trimmed_data.xlsx"); % Will need to rewrite trim point ID's to replace the . with a _ to avoid 1.1 being the same as 1.10

[r,c] = size(tps);

trimpoint_struct_arr = [];
for i = 1:1:r
    s = struct('num', i);
    trimpoint_struct_arr = [trimpoint_struct_arr; s];
end

% Initialize struct

for i = 1:1:r

    current_tp_row = tps(i, :);
    trimpoint_struct_arr(i).tp_id = current_tp_row{1, 1};

    u = current_tp_row{1, 4};
    v = current_tp_row{1, 5};
    w = current_tp_row{1, 6};
    p = current_tp_row{1, 7};
    q = current_tp_row{1, 8};
    r = current_tp_row{1, 9};
    q0 = current_tp_row{1, 10};
    q1 = current_tp_row{1, 11};
    q2 = current_tp_row{1, 12};
    q3 = current_tp_row{1, 13};

    u1 = current_tp_row{1, 14};
    u2 = current_tp_row{1, 15};
    u3 = current_tp_row{1, 16};

    curr_t = floor(trimpoint_struct_arr(i).tp_id);
    frac_burn_time = curr_t/burn_time;

    if (curr_t <= 8)
        rho = 1.15598; %density at 600 m above sea level
    else
        rho = 1.06862; %density at 1400 m above sea level
    end

    m = (1 - frac_burn_time)*m_0 + frac_burn_time*m_f;
    Ixx = (1 - frac_burn_time)*Ixx_0 + frac_burn_time*Ixx_f;
    Iyy = (1 - frac_burn_time)*Iyy_0 + frac_burn_time*Iyy_f;
    Izz = (1 - frac_burn_time)*Izz_0 + frac_burn_time*Izz_f;

    trimpoint_struct_arr(i).A = [                                                                  -(2*rho*u*((4.4378*v^2)/u^2 + 0.1954) - (8.8756*rho*v^2*(u^2 + v^2 + w^2))/u^3)/m,                                                                 r - (2*rho*v*((4.4378*v^2)/u^2 + 0.1954) + (8.8756*rho*v*(u^2 + v^2 + w^2))/u^2)/m,      - q - (2*rho*w*((4.4378*v^2)/u^2 + 0.1954))/m,                   0,                  -w,                   v,  -4*g*q0,   -4*g*q1,         0,         0;
((23.2736*rho*v^3*(u^2 + v^2 + w^2))/u^4 - 2*rho*v*((11.6368*v^2)/u^2 + 7.3944) + (rho*v*((11.6368*v^2)/u^2 + 7.3944)*(u^2 + v^2 + w^2))/u^2)/m - r, -((23.2736*rho*v^2*(u^2 + v^2 + w^2))/u^3 + (2*rho*v^2*((11.6368*v^2)/u^2 + 7.3944))/u + (rho*((11.6368*v^2)/u^2 + 7.3944)*(u^2 + v^2 + w^2))/u)/m, p - (2*rho*v*w*((11.6368*v^2)/u^2 + 7.3944))/(m*u),                   w,                   0,                  -u,  -2*g*q3,   -2*g*q2,   -2*g*q1,   -2*g*q0;
                                                                                                                                                  q,                                                                                                                                                 -p,                                                  0,                  -v,                   u,                   0,   2*g*q2,   -2*g*q3,    2*g*q0,   -2*g*q1;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0,                   0, (r*(Iyy - Izz))/Ixx, (q*(Iyy - Izz))/Ixx,        0,         0,         0,         0;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0, (r*(Ixx - Izz))/Iyy,                   0, (p*(Ixx - Izz))/Iyy,        0,         0,         0,         0;
                                                                                          (5.1244*rho*v - (2.5622*rho*v*(u^2 + v^2 + w^2))/u^2)/Izz,                                                                                        ((5.1244*rho*v^2)/u + (2.5622*rho*(u^2 + v^2 + w^2))/u)/Izz,                           (5.1244*rho*v*w)/(Izz*u), (q*(Ixx - Iyy))/Izz, (p*(Ixx - Iyy))/Izz,                   0,        0,         0,         0,         0;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0,          -0.5000*q1,          -0.5000*q2,          -0.5000*q3,        0, -0.5000*p, -0.5000*q, -0.5000*r;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0,           0.5000*q0,          -0.5000*q3,           0.5000*q2, 0.5000*p,         0,  0.5000*r, -0.5000*q;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0,           0.5000*q3,           0.5000*q0,          -0.5000*q1, 0.5000*q, -0.5000*r,         0,  0.5000*p;
                                                                                                                                                  0,                                                                                                                                                  0,                                                  0,          -0.5000*q2,           0.5000*q1,           0.5000*q0, 0.5000*r,  0.5000*q, -0.5000*p,         0];
    trimpoint_struct_arr(i).B = [   0,     0, 1/m;
    0,     0,   0;
    0,     0,   0;
1/Ixx,     0,   0;
    0, 1/Iyy,   0;
    0,     0,   0;
    0,     0,   0;
    0,     0,   0;
    0,     0,   0;
    0,     0,   0];


    trimpoint_struct_arr(i).Q = diag(ones(10, 1));
    trimpoint_struct_arr(i).R = diag(ones(3,1));

    trimpoint_struct_arr(i).x0 = [u, v, w, p, q, r, q0, q1, q2, q3];
    trimpoint_struct_arr(i).u0 = [u1, u2, u3]; %M_roll, M_pitch, thrust

    % TODO: Need xdot0

end