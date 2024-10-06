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
tps = readtable("trimmed_data_true_5s.xlsx"); % Will need to rewrite trim point ID's to replace the . with a _ to avoid 1.1 being the same as 1.10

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

    xDot0 = current_tp_row{1,3};
    xDot0 = xDot0{1};
    xDot0 = strrep(xDot0, '[', '');
    xDot0 = strrep(xDot0, ']', '');
    xDot0 = str2double(split(xDot0, ',')); % 9x1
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

    u_true = current_tp_row{1, 19};
    v_true = current_tp_row{1, 20};
    w_true = current_tp_row{1, 21};
    p_true = current_tp_row{1, 22};
    q_true = current_tp_row{1, 23};
    r_true = current_tp_row{1, 24};
    q0_true = current_tp_row{1, 25};
    q1_true = current_tp_row{1, 26};
    q2_true = current_tp_row{1, 27};
    q3_true = current_tp_row{1, 28};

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

    trimpoint_struct_arr(i).x0 = [u, p, r, q1, q3];
    trimpoint_struct_arr(i).u0 = [u1, u3]; %M_roll, M_yaw

    trimpoint_struct_arr(i).t = floor(trimpoint_struct_arr(i).tp_id);

    trimpoint_struct_arr(i).x0_true = [p_true, r_true, q1_true, q3_true]';
    
    %trimpoint_struct_arr(i).xdot0 = PB_rocket_model_2([u v w p q r q0 q1 q2 q3], [u1 u3 u4], trimpoint_struct_arr(i).t); %Need to modify this

end