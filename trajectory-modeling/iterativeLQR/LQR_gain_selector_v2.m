% Define the LQR_gain_selector function
function [A, B, K, xdot0, x0, u0] = LQR_gain_selector_v2(x, t, trimpoint_struct_arr)
% LQR_gain_selector Gets the current LQR config based on the current state and time
%
% x - current state (9x1)
% t - current time
% trimpoint_struct_arr - list of all LQR configs to reference

    % % Load data (assuming the file is in the current directory)
    % table = readtable('trimmed_data_no_yaw.csv');
    % 
    % % Extract relevant columns as arrays
    % time_table = table{:, 1};     % Time column
    % xdot0_table = table{:, 5};    % Actual xdot
    % 
    % % Extract u, v, w (columns 6, 7, 8)
    % u_table = table{:, 6};        % Actual u
    % v_table = table{:, 7};        % Actual v
    % w_table = table{:, 8};        % Actual w
    % 
    % % Extract p, q, r (columns 9, 10, 11)
    % p_table = table{:, 9};        % Actual p
    % q_table = table{:, 10};       % Actual q
    % r_table = table{:, 11};       % Actual r
    % 
    % % Extract q0, q1, q2, q3 (columns 12, 13, 14, 15)
    % q0_table = table{:, 12};      % Actual q0
    % q1_table = table{:, 13};      % Actual q1
    % q2_table = table{:, 14};      % Actual q2
    % q3_table = table{:, 15};      % Actual q3
    % 
    % % Extract u1, u2 (columns 16, 17) - control inputs
    % u1_table = table{:, 16};      % Control input u1
    % u2_table = table{:, 17};      % Control input u2
    % 
    % % Extract K gains (assuming it's in the last column)
    % K_table = [trimpoint_struct_arr(:).K]      % K gains

    % Variables from input
    u = x(1);
    v = x(2);
    w = x(3);
    q3 = x(9);

    % Set t to a nonzero integer (1-12)
    t = round(t);
    if (t < 1.0)
        t = 1.0;
    end

    % Get airspeed
    airspeed = sqrt(u^2 + v^2 + w^2);

    % Find the matching time index
    t_values = [trimpoint_struct_arr.t];  % Extract all t values into an array
    ind = (t_values == t);  % Compare t_values to t

    % Check if any time matches
    if ~any(ind)
        K = zeros(size(trimpoint_struct_arr(1).K));
        xdot0 = zeros(size(trimpoint_struct_arr(1).xdot0));
        x0 = zeros(size(trimpoint_struct_arr(1).x0));
        u0 = zeros(size(trimpoint_struct_arr(1).u0));
        A = zeros(size(trimpoint_struct_arr(1).A));
        B = zeros(size(trimpoint_struct_arr(1).B));
        assert(false,'ERROR: No matching time found in the LQR config array\n');
        return;
    end

    % Calculate the differences for the matching rows
    speedDiff = arrayfun(@(s) abs(s.x0(1) - airspeed), trimpoint_struct_arr(ind));
    attitudeDiff = arrayfun(@(s) abs(s.x0(end) - q3), trimpoint_struct_arr(ind));
    distance = sqrt(speedDiff.^2 + attitudeDiff.^2);

    % Find the minimum distance and its index
    [min_value, min_index] = min(distance);

    % Extract the corresponding K gain
    K_sublist = {trimpoint_struct_arr(ind).K};
    K = K_sublist{min_index};
    
    % Extract additional data (xdot0, x0, u0)
    % Extract xdot0 and index using min_index
    xdot0_sublist = {trimpoint_struct_arr(ind).xdot0};  % Create a cell array
    xdot0 = xdot0_sublist{min_index};  % Get the element corresponding to min_index
    
    % Construct x0 (state vector)
    x0_sublist = {trimpoint_struct_arr(ind).x0_true};  % THIS IS X0 TRUE, not trim point!!!
    x0 = x0_sublist{min_index};  % Get the element corresponding to min_index
    
    % Extract u0 (control input vector)
    u0_sublist = {trimpoint_struct_arr(ind).u0};  % Create a cell array
    u0 = u0_sublist{min_index};  % Get the element corresponding to min_index

    % Extract A
    A_sublist = {trimpoint_struct_arr(ind).A};  % Create a cell array
    A = A_sublist{min_index};  % Get the element corresponding to min_index

    % Extract B
    B_sublist = {trimpoint_struct_arr(ind).B};  % Create a cell array
    B = B_sublist{min_index};  % Get the element corresponding to min_index

end
