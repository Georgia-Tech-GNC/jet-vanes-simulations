%% Script to Take In Excel Sheet of trim points to produce an array of structs with A, B matrices and trim values for attitude dynamics and controls
%% Rocket values
% clear;clc;close all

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
tps = readtable("trimmed_data_5s_9s.csv"); % Will need to rewrite trim point ID's to replace the . with a _ to avoid 1.1 being the same as 1.10

[r,c] = size(tps);

trimpoint_struct_arr = [];
for i = 1:1:r
    s = struct('num', i);
    trimpoint_struct_arr = [trimpoint_struct_arr; s];
end

%% Initialize struct

for i = 1:1:r

    current_tp_row = tps(i, :);
    trimpoint_struct_arr(i).tp_id = current_tp_row{1, 1};

    xDot0 = current_tp_row{1,3};
    %xDot0 = xDot0{1};
    xDot0 = strrep(xDot0, '[', '');
    xDot0 = strrep(xDot0, ']', '');
    xDot0 = str2double(split(xDot0, ';')); % 9x1
    xDot0 = xDot0([1 2 3 4 5 6 8 9 10]);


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

    u1 = current_tp_row{1, 14}; % M_roll
    u2 = current_tp_row{1, 15}; % M_pitch
    u3 = current_tp_row{1, 16}; % M_yaw
    u4 = current_tp_row{1, 17}; % Thrust

    u_true = current_tp_row{1, 18};
    v_true = current_tp_row{1, 19};
    w_true = current_tp_row{1, 20};
    p_true = current_tp_row{1, 21};
    q_true = current_tp_row{1, 22};
    r_true = current_tp_row{1, 23};
    q0_true = current_tp_row{1, 24};
    q1_true = current_tp_row{1, 25};
    q2_true = current_tp_row{1, 26};
    q3_true = current_tp_row{1, 27};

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

trimpoint_struct_arr(i).A = [                                                    ((0.7236*rho*v^2*(u^2 + v^2 + w^2))/u^3 - 2*rho*u*((0.3618*v^2)/u^2 + 0.0066) + (2.0560*rho*v^2)/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - (2.0560*rho*v^2*(u^2 + v^2 + w^2))/(u^3*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) + (9.1903e-06*rho*v^2*(u^2 + v^2 + w^2))/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/m,                                                      r + ((2.0560*rho*v^3)/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - 2*rho*v*((0.3618*v^2)/u^2 + 0.0066) - (0.7236*rho*v*(u^2 + v^2 + w^2))/u^2 + (2.0560*rho*v*(u^2 + v^2 + w^2))/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) + (9.1903e-06*rho*v^3*(u^2 + v^2 + w^2))/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/m, ((2.0560*rho*v^2*w)/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - 2*rho*w*((0.3618*v^2)/u^2 + 0.0066) + (9.1903e-06*rho*v^2*w*(u^2 + v^2 + w^2))/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/m - q,                    0,                  -w,                    v,   -4*g*q1,         0,         0;
((0.7236*rho*v^3*(u^2 + v^2 + w^2))/u^4 + (rho*v*((0.3618*v^2)/u^2 + 0.0066)*(u^2 + v^2 + w^2))/u^2 + (2.0560*rho*v)/((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931) - 2*rho*v*((0.3618*v^2)/u^2 + 0.0066) + (9.1903e-06*rho*v*(u^2 + v^2 + w^2))/(((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000) - (1.0280*rho*v*(u^2 + v^2 + w^2))/(u^2*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)))/m - r, -((2*rho*v^2*((0.3618*v^2)/u^2 + 0.0066))/u + (rho*((0.3618*v^2)/u^2 + 0.0066)*(u^2 + v^2 + w^2))/u + (0.7236*rho*v^2*(u^2 + v^2 + w^2))/u^3 - (2.0560*rho*v^2)/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - (1.0280*rho*(u^2 + v^2 + w^2))/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - (9.1903e-06*rho*v^2*(u^2 + v^2 + w^2))/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/m,   p + ((2.0560*rho*v*w)/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)) - (2*rho*v*w*((0.3618*v^2)/u^2 + 0.0066))/u + (9.1903e-06*rho*v*w*(u^2 + v^2 + w^2))/(u*((- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 3.5931)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/m,                    w,                   0,                   -u,   -2*g*q2,   -2*g*q1,   -2*g*q0;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  q,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       -p,                                                                                                                                                                                                                                                                                                                                             0,                   -v,                   u,                    0,   -2*g*q3,    2*g*q0,   -2*g*q1;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        0,                                                                                                                                                                                                                                                                                                                                             0,                    0, (r*(Iyy - Izz))/Ixx,  (q*(Iyy - Izz))/Ixx,         0,         0,         0;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        0,                                                                                                                                                                                                                                                                                                                                             0, -(r*(Ixx - Izz))/Iyy,                   0, -(p*(Ixx - Izz))/Iyy,         0,         0,         0;
                                                                                           -(rho*((0.0097*v)/u^2 - (4.7191e-04*v)/((16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000) + (3.1357*v)/(u^2*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155)))*(u^2 + v^2 + w^2) - 2*rho*u*((0.0097*v)/u + (3.1357*v)/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155))))/Izz,                                                                                                          (2*rho*v*((0.0097*v)/u + (3.1357*v)/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155))) + rho*(0.0097/u + 3.1357/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155)) + (4.7191e-04*v^2)/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))*(u^2 + v^2 + w^2))/Izz,            (2*rho*w*((0.0097*v)/u + (3.1357*v)/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155))) + (4.7191e-04*rho*v*w*(u^2 + v^2 + w^2))/(u*(16.8340*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^(1/2) + 27.8155)^2*(- 8.9400e-06*u^2 - 8.9400e-06*v^2 - 8.9400e-06*w^2 + 1)^0.5000))/Izz,  (q*(Ixx - Iyy))/Izz, (p*(Ixx - Iyy))/Izz,                    0,         0,         0,         0;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        0,                                                                                                                                                                                                                                                                                                                                             0,            0.5000*q0,          -0.5000*q3,            0.5000*q2,         0,  0.5000*r, -0.5000*q;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        0,                                                                                                                                                                                                                                                                                                                                             0,            0.5000*q3,           0.5000*q0,           -0.5000*q1, -0.5000*r,         0,  0.5000*p;
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        0,                                                                                                                                                                                                                                                                                                                                             0,           -0.5000*q2,           0.5000*q1,            0.5000*q0,  0.5000*q, -0.5000*p,         0];
 


%Don't put anything on this line
trimpoint_struct_arr(i).B = [    0,     0,     0, 0.9200/m;
    0,     0,     0,        0;
    0,     0,     0,        0;
1/Ixx,     0,     0,        0;
    0, 1/Iyy,     0,        0;
    0,     0, 1/Izz,        0;
    0,     0,     0,        0;
    0,     0,     0,        0;
    0,     0,     0,        0];


% trimpoint_struct_arr(i).A = [                   0, (r*(Iyy - Izz))/Ixx,  (q*(Iyy - Izz))/Ixx,        0,         0,         0,         0;
% -(r*(Ixx - Izz))/Iyy,                   0, -(p*(Ixx - Izz))/Iyy,        0,         0,         0,         0;
%  (q*(Ixx - Iyy))/Izz, (p*(Ixx - Iyy))/Izz,                    0,        0,         0,         0,         0;
%           -0.5000*q1,          -0.5000*q2,           -0.5000*q3,        0, -0.5000*p, -0.5000*q, -0.5000*r;
%            0.5000*q0,          -0.5000*q3,            0.5000*q2, 0.5000*p,         0,  0.5000*r, -0.5000*q;
%            0.5000*q3,           0.5000*q0,           -0.5000*q1, 0.5000*q, -0.5000*r,         0,  0.5000*p;
%           -0.5000*q2,           0.5000*q1,            0.5000*q0, 0.5000*r,  0.5000*q, -0.5000*p,         0];
%Don't put anything on this line
% trimpoint_struct_arr(i).B = [1/Ixx,     0;
%     0,     0;
%     0, 1/Izz;
%     0,     0;
%     0,     0;
%     0,     0;
%     0,     0];

    trimpoint_struct_arr(i).xdot0 = xDot0;

    % want to make controlled M_pitch and thrust inputs output
    % negligible values. Aka all the gains for rows 2 and 4 are 
    % really small
    % set Q for u, q, q2 really high (i guess v and w too)
    % set R for M_pitch and Thrust really high
    % both of these are relative to all the other Q's and R's

    trimpoint_struct_arr(i).t = floor(trimpoint_struct_arr(i).tp_id);

    if trimpoint_struct_arr(i).t == 5 || trimpoint_struct_arr(i).t == 6 || trimpoint_struct_arr(i).t == 10 || trimpoint_struct_arr(i).t == 11
    trimpoint_struct_arr(i).Q = diag(ones(9, 1));
    % increase Q -> drive to zero faster
    trimpoint_struct_arr(i).Q(1,1) = 0.01;%1; % u
    trimpoint_struct_arr(i).Q(2,2) = 0.01;%1;% v
    trimpoint_struct_arr(i).Q(3,3) = 0.01;%1; % w
    trimpoint_struct_arr(i).Q(4,4) = 100;%1; % p
    trimpoint_struct_arr(i).Q(5,5) = 0.01;%0.1; % q
    trimpoint_struct_arr(i).Q(6,6) = 100000;%1; % r
    trimpoint_struct_arr(i).Q(7,7) = 10;%1; % q1
    trimpoint_struct_arr(i).Q(8,8) = 0.01;%1; % q2
    trimpoint_struct_arr(i).Q(9,9) = 100000;%1; % q3

    Q_scaleFactor = 0.1;
    trimpoint_struct_arr(i).Q = trimpoint_struct_arr(i).Q .* Q_scaleFactor;

    % increase R -> drive to zero slower/minimizes use of control
    trimpoint_struct_arr(i).R = diag(ones(4,1));
    trimpoint_struct_arr(i).R(1,1) = 0.001;%0.0001; % M_roll
    trimpoint_struct_arr(i).R(2,2) = 1000;%1000;% M_pitch
    trimpoint_struct_arr(i).R(3,3) = 0.01;%0.0001; % M_yaw
    trimpoint_struct_arr(i).R(4,4) = 1000;%100; % Thrust

    R_scaleFactor = 1;
    trimpoint_struct_arr(i).R = trimpoint_struct_arr(i).R .* R_scaleFactor;

    else
        trimpoint_struct_arr(i).Q = diag(ones(9, 1));
        % increase Q -> drive to zero faster
        trimpoint_struct_arr(i).Q(1,1) = 0.01;%1; % u
        trimpoint_struct_arr(i).Q(2,2) = 0.01;%1;% v
        trimpoint_struct_arr(i).Q(3,3) = 0.01;%1; % w
        trimpoint_struct_arr(i).Q(4,4) = 1000;%1; % p
        trimpoint_struct_arr(i).Q(5,5) = 0.01;%0.1; % q
        trimpoint_struct_arr(i).Q(6,6) = 1000;%1; % r
        trimpoint_struct_arr(i).Q(7,7) = 1000;%1; % q1
        trimpoint_struct_arr(i).Q(8,8) = 0.01;%1; % q2
        trimpoint_struct_arr(i).Q(9,9) = 1000;%1; % q3

        Q_scaleFactor = 0.01;
        trimpoint_struct_arr(i).Q = trimpoint_struct_arr(i).Q .* Q_scaleFactor;

        % increase R -> drive to zero slower/minimizes use of control
        trimpoint_struct_arr(i).R = diag(ones(4,1));
        trimpoint_struct_arr(i).R(1,1) = 0.01;%0.0001; % M_roll
        trimpoint_struct_arr(i).R(2,2) = 1000;%1000;% M_pitch
        trimpoint_struct_arr(i).R(3,3) = 0.01;%0.0001; % M_yaw
        trimpoint_struct_arr(i).R(4,4) = 100;%100; % Thrust

        R_scaleFactor = 1;
        trimpoint_struct_arr(i).R = trimpoint_struct_arr(i).R .* R_scaleFactor;
    end

    trimpoint_struct_arr(i).K = lqr(trimpoint_struct_arr(i).A, trimpoint_struct_arr(i).B, trimpoint_struct_arr(i).Q, trimpoint_struct_arr(i).R);
    trimpoint_struct_arr(i).relativeInput = trimpoint_struct_arr(i).K * ones(9,1);

    %[X, trimpoint_struct_arr(i).K, L] = icare(trimpoint_struct_arr(i).A, trimpoint_struct_arr(i).B, trimpoint_struct_arr(i).Q, trimpoint_struct_arr(i).R);
    
    %icare returns [] for K when the associated Hamiltonian matrix has eigenvalues on the imaginary axis.
    %icare returns [] when pencil is singular, that is, [B;S;R] is rank deficient.

    trimpoint_struct_arr(i).x0 = [u, v, w, p, q, r, q1, q2, q3]';
    trimpoint_struct_arr(i).u0 = [u1, u2, u3, u4]'; %M_roll, M_pitch, M_yaw, thrust
    
    % trimpoint_struct_arr(i).initState = [0.05729;0.001;0;0;0;0;0;0;0];

    % trimpoint_struct_arr(i).startTime = floor(trimpoint_struct_arr(i).tp_id);

    

    trimpoint_struct_arr(i).x0_true = [u_true, v_true, w_true, p_true, q_true, r_true, q1_true, q2_true, q3_true]';

end

trimpoint_struct_arr;