% Define the LQR_gain_selector function
function [K, xdot0, x0, u0] = LQR_gain_selector(x, t)

    % Load data (assuming the file is in the current directory)
    table = readtable('trimmed_data_no_yaw.csv');
    
    % Extract relevant columns as arrays
    time_table = table{:, 1};     % Time column
    xdot0_table = table{:, 5};    % Actual xdot
    
    % Extract u, v, w (columns 6, 7, 8)
    u_table = table{:, 6};        % Actual u
    v_table = table{:, 7};        % Actual v
    w_table = table{:, 8};        % Actual w
    
    % Extract p, q, r (columns 9, 10, 11)
    p_table = table{:, 9};        % Actual p
    q_table = table{:, 10};       % Actual q
    r_table = table{:, 11};       % Actual r
    
    % Extract q0, q1, q2, q3 (columns 12, 13, 14, 15)
    q0_table = table{:, 12};      % Actual q0
    q1_table = table{:, 13};      % Actual q1
    q2_table = table{:, 14};      % Actual q2
    q3_table = table{:, 15};      % Actual q3
    
    % Extract u1, u2 (columns 16, 17) - control inputs
    u1_table = table{:, 16};      % Control input u1
    u2_table = table{:, 17};      % Control input u2
    
    % Extract K gains (assuming it's in the last column)
    K_table = table{:, end};      % K gains

    % Variables from input
    u = x(1);
    v = x(2);
    w = x(3);
    q3 = x(9);

    % Round the time t
    t = round(t);

    % Get airspeed
    airspeed = sqrt(u^2 + v^2 + w^2);

    % Find the matching time index
    ind = (time_table == t);

    % Check if any time matches
    if ~any(ind)
        K = [];
        xdot0 = [];
        x0 = [];
        u0 = [];
        return;
    end

    % Calculate the differences for the matching rows
    speedDiff = abs(u_table(ind) - airspeed);
    attitudeDiff = abs(q3_table(ind) - q3);  
    distance = sqrt(speedDiff.^2 + attitudeDiff.^2);

    % Find the minimum distance and its index
    [min_value, min_index] = min(distance)

    % Extract the corresponding K gain, xdot0, u0, x0
    K = K_table(ind);
    K = K(min_index);  % Get the K gain at the min distance

    % Extract additional data (xdot0, x0, u0)
    xdot0 = xdot0_table(ind);
    xdot0 = xdot0(min_index);

    % Construct x0 (state vector) using u, v, w, p, q, r, q0, q1, q2, q3
    u_selected = u_table(ind);
    v_selected = v_table(ind);
    w_selected = w_table(ind);
    p_selected = p_table(ind);
    q_selected = q_table(ind);
    r_selected = r_table(ind);
    q0_selected = q0_table(ind);
    q1_selected = q1_table(ind);
    q2_selected = q2_table(ind);
    q3_selected = q3_table(ind);
    
    % Create the state vector x0
    x0 = [u_selected(min_index); v_selected(min_index); w_selected(min_index); ...
          p_selected(min_index); q_selected(min_index); r_selected(min_index); ...
          q0_selected(min_index); q1_selected(min_index); q2_selected(min_index); ...
          q3_selected(min_index)];

    % Extract u0 (control input vector)
    u1_selected = u1_table(ind);
    u2_selected = u2_table(ind);
    u0 = [u1_selected(min_index); u2_selected(min_index)];
end
