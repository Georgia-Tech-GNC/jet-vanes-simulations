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

    trimpoint_struct_arr(i).t = floor(trimpoint_struct_arr(i).tp_id);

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
    u2 = 0;
    u3 = current_tp_row{1, 15};
    u4 = current_tp_row{1, 16};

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

trimpoint_struct_arr(i).A = [0, (q*(Iyy - Izz))/Ixx, 0, 0;
                            (q*(Ixx - Iyy))/Izz, 0, 0, 0;
                            0.5000*q0, 0.5000*q2, 0, -0.5000*q;
                            -0.5000*q2, 0.5000*q0, 0.5000*q, 0];


%Don't put anything on this line
trimpoint_struct_arr(i).B = [1/Ixx,     0;
                                0, 1/Izz;
                                0,     0;
                                 0,     0];

    trimpoint_struct_arr(i).Q = diag(ones(4, 1)); % TODO: Formulate Q weights for use in finding gain matrix K
    trimpoint_struct_arr(i).R = diag(ones(2,1)); % TODO: Formulate R weights for use in finding gain matrix K

    trimpoint_struct_arr(i).K = lqr(trimpoint_struct_arr(i).A, trimpoint_struct_arr(i).B, trimpoint_struct_arr(i).Q, trimpoint_struct_arr(i).R);

    trimpoint_struct_arr(i).x0 = [u, v, w, p, q, r, q1, q2, q3];
    trimpoint_struct_arr(i).u0 = [u1, u2, u3, u4]; %M_roll, M_pitch, M_yaw, thrust
    
    %trimpoint_struct_arr(i).xdot0 = PB_rocket_model_2([u v w p q r q0 q1 q2 q3], [u1 u3 u4], trimpoint_struct_arr(i).t); %Need to modify this

end