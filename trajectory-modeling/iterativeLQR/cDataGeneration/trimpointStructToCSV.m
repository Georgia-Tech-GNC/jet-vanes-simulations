% Open a file for writing the CSV
filename = 'lqr_gains.csv';
fid = fopen(filename, 'w');

% Loop through each time entry and write the corresponding state and gains
for i = 1:size(trimpoint_struct_arr, 1)
    % Write time
    fprintf(fid, '%.1f', trimpoint_struct_arr(i).t);  
    % Write u
    fprintf(fid, ',%.6f', trimpoint_struct_arr(i).x0(1));  
    
    % Write q3
    fprintf(fid, ',%.6f', trimpoint_struct_arr(i).x0(end)); 

    % Write gains (36 gains)    
    K = trimpoint_struct_arr(i).K;
    K_flat = reshape(K', 1, []);
    fprintf(fid, ',%.6f', K_flat);  % Write gain matrix (36 values)

    % New line for the next time point
    fprintf(fid, '\n');
end

% Close the file
fclose(fid);

disp(['LQR gains exported to ', filename]);
