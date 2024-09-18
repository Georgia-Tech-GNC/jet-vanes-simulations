%% Script to Take In Excel Sheet of trim points to produce an array of structs with A, B matrices and trim values for attitude dynamics and controls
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
tps = readtable("trimmed_data_true.xlsx"); % Will need to rewrite trim point ID's to replace the . with a _ to avoid 1.1 being the same as 1.10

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

    trimpoint_struct_arr(i).Q = diag(ones(9, 1));
    trimpoint_struct_arr(i).R = diag(ones(4,1));

    trimpoint_struct_arr(i).K = lqr(trimpoint_struct_arr(i).A, trimpoint_struct_arr(i).B, trimpoint_struct_arr(i).Q, trimpoint_struct_arr(i).R);

    %[X, trimpoint_struct_arr(i).K, L] = icare(trimpoint_struct_arr(i).A, trimpoint_struct_arr(i).B, trimpoint_struct_arr(i).Q, trimpoint_struct_arr(i).R);
    
    %icare returns [] for K when the associated Hamiltonian matrix has eigenvalues on the imaginary axis.
    %icare returns [] when pencil is singular, that is, [B;S;R] is rank deficient.

    trimpoint_struct_arr(i).x0 = [u, v, w, p, q, r, q1, q2, q3];
    trimpoint_struct_arr(i).u0 = [u1, u2, u3]; %M_roll, M_yaw, thrust

    trimpoint_struct_arr(i).xdot0 = PB_rocket_model([u v w p q r q0 q1 q2 q3], [u1 u2 u3]); %Need to modify this

    % TODO: Need xdot0

end
