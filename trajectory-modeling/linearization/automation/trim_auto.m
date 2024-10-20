clear 
close all
clc

data = readtable("trim_point_data.csv");
numRows = height(data);

second_table = data.Second;
variation_table = data.Variation;
u_table = data.u;  
r_table = data.r;
q0_table = data.q0;
q3_table = data.q3;
yaw_table = data.Yaw;
thrust_table = data.Thrust;

trimmed_trimPointID = strings(numRows, 1); 
trimmed_costFunction = zeros(numRows, 1);   
trimmed_xdot = cell(numRows, 1);
trimmed_u = zeros(numRows, 1);
trimmed_v = zeros(numRows, 1);
trimmed_w = zeros(numRows, 1);
trimmed_p = zeros(numRows, 1);
trimmed_q = zeros(numRows, 1);
trimmed_r = zeros(numRows, 1);
trimmed_q0 = zeros(numRows, 1);
trimmed_q1 = zeros(numRows, 1);
trimmed_q2 = zeros(numRows, 1);
trimmed_q3 = zeros(numRows, 1);
trimmed_Roll = zeros(numRows, 1);
trimmed_Pitch = zeros(numRows, 1);
trimmed_Yaw = zeros(numRows, 1);
trimmed_thrust = zeros(numRows, 1);

true_u = zeros(numRows, 1);
true_v = zeros(numRows, 1);
true_w = zeros(numRows, 1);
true_p = zeros(numRows, 1);
true_q = zeros(numRows, 1);
true_r = zeros(numRows, 1);
true_q0 = ones(numRows, 1);
true_q1 = zeros(numRows, 1);
true_q2 = zeros(numRows, 1);
true_q3 = zeros(numRows, 1);

for i = 1:numRows
    Z = [second_table(i) variation_table(i) u_table(i) r_table(i) q0_table(i) q3_table(i) yaw_table(i) thrust_table(i) i];
    [f0, XdotStar, ZStar] = trim_PB_rocket_model_auto(Z);

    trimmed_trimPointID(i) = sprintf('%d.%d', second_table(i), variation_table(i));
    trimmed_costFunction(i) = f0;
    trimmed_xdot{i} = mat2str(XdotStar);
    trimmed_u(i) = ZStar(1);
    trimmed_v(i) = ZStar(2);
    trimmed_w(i) = ZStar(3);
    trimmed_p(i) = ZStar(4);
    trimmed_q(i) = ZStar(5);
    trimmed_r(i) = ZStar(6);
    trimmed_q0(i) = ZStar(7);
    trimmed_q1(i) = ZStar(8);
    trimmed_q2(i) = ZStar(9);
    trimmed_q3(i) = ZStar(10);
    trimmed_Roll(i) = ZStar(11);
    trimmed_Yaw(i) = ZStar(12);
    trimmed_thrust(i) = ZStar(13);
end

true_u = trimmed_u;

index_s_5_6 = (second_table >= 5 & second_table <= 6);
index_s_9_10 = (second_table >= 9 & second_table <= 10);
index_s_5_to_10 = (second_table >= 5 & second_table <= 10);

true_q0(index_s_5_to_10) = 0.9962;
true_q3(index_s_5_to_10) = 0.0872;
true_r(index_s_5_6) = 0.1745;
true_r(index_s_9_10) = -0.1745;


% Create a table using the preallocated column vectors
trimmedDataTable = table(trimmed_trimPointID, trimmed_costFunction, trimmed_xdot, ...
                         trimmed_u, trimmed_v, trimmed_w, ...
                         trimmed_p, trimmed_q, trimmed_r, ...
                         trimmed_q0, trimmed_q1, trimmed_q2, trimmed_q3, ...
                         trimmed_Roll, trimmed_Pitch, trimmed_Yaw, trimmed_thrust, ...
                         true_u, true_v, true_w, ...
                         true_p, true_q, true_r, ...
                         true_q0, true_q1, true_q2, true_q3);

% Optionally, you can rename the columns in the table to something meaningful
trimmedDataTable.Properties.VariableNames = {'TrimPointID', 'CostFunction', 'Xdot', ...
                                             'Trimmed_U', 'Trimmed_V', 'Trimmed_W', ...
                                             'Trimmed_P', 'Trimmed_Q', 'Trimmed_R', ...
                                             'Trimmed_Q0', 'Trimmed_Q1', 'Trimmed_Q2', 'Trimmed_Q3', ...
                                             'Trimmed_Roll', 'Trimmed_Pitch', 'Trimmed_Yaw', 'Trimmed_Thrust', ...
                                             'True_U', 'True_V', 'True_W', ...
                                             'True_P', 'True_Q', 'True_R', ...
                                             'True_Q0', 'True_Q1', 'True_Q2', 'True_Q3'};

% Write the table to a CSV file
writetable(trimmedDataTable, 'trimmed_data.csv');

